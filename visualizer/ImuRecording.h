#pragma once

#include "DataBuffer.h"
#include "MagEllipsoidCalib.h"
#include "MagFieldMap.h"
#include "ZenTypes.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

class ImuRecording {
public:
    static constexpr int kRate = 100;
    enum class State { Idle, Starting, Recording, Stopping };

    struct AutoDecision {
        std::string status;
        std::string candidate;
        std::string active;
        bool useHeading = false;
        std::optional<double> score;
        std::optional<double> next;
    };

    struct RouteConfig {
        bool reference;
        double signedStepCm;
        MagEllipsoidCalib::Result calibration;
    };

    explicit ImuRecording(int rate = kRate, bool fullStream = true, bool lowPrecision = false)
        : m_sampleRate(rate), m_fullStream(fullStream), m_lowPrecision(lowPrecision) {}

    static const char* profileName(bool fullStream, bool lowPrecision) {
        if (fullStream) return "Full";
        return lowPrecision ? "9-axis (16-bit)" : "9-axis (32-bit)";
    }

    struct Summary {
        std::string path;
        std::string autoPath;
        std::string routePath;
        std::string status;
        uint64_t actual = 0;
        unsigned routeStations = 0;
        uint64_t missing = 0;
        uint64_t missingBursts = 0;
        uint64_t longestMissingBurst = 0;
        uint64_t discontinuities = 0;
        int frameStep = 0;
        double duration = 0.0;
        double receivedRate = 0.0;
        double maxSensorGap = 0.0;
        double maxArrivalGap = 0.0;

        bool hasLossEstimate() const { return frameStep > 0 && discontinuities == 0; }
        double lossPercent() const { return 100.0 * missing / (actual + missing); }
    };

    // The GUI submits requests. The acquisition thread owns the file and counters.
    void setAvailable(bool available) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_available = available;
    }

    bool requestStart(std::optional<RouteConfig> route = std::nullopt) {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_available || state() != State::Idle) return false;
        if (route && (!std::isfinite(route->signedStepCm) || std::abs(route->signedStepCm) < 0.01
            || !route->calibration.ok || !std::isfinite(route->calibration.fieldMag)
            || route->calibration.fieldMag <= 0.0)) return false;
        m_route = route;
        m_routeFailed.store(false);
        m_state.store(State::Starting);
        return true;
    }

    void requestStop() {
        auto expected = State::Recording;
        m_state.compare_exchange_strong(expected, State::Stopping);
    }

    State state() const { return m_state.load(); }

    std::string path() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_activePath;
    }

    std::optional<Summary> takeSummary() {
        std::lock_guard<std::mutex> lock(m_mutex);
        auto result = std::move(m_completed);
        m_completed.reset();
        return result;
    }

    bool markAutoArrival(double now, const std::string& cell) {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (state() != State::Recording || cell.empty()
            || !queueAutoEvent({now, "arrival", cell, std::nullopt})) return false;
        m_trueCell = cell;
        m_autoMoving = false;
        // Capture the first decision after crossing the station boundary.
        m_lastAuto.reset();
        return true;
    }

    bool autoMoving() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return state() == State::Recording && m_autoMoving;
    }

    bool markAutoMoving(double now) {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (state() != State::Recording || m_autoMoving
            || !queueAutoEvent({now, "moving", m_trueCell, std::nullopt})) return false;
        m_trueCell.clear();
        m_autoMoving = true;
        m_lastAuto.reset();
        return true;
    }

    bool markRouteStation(double now, double positionCm) {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (state() != State::Recording || !m_route || m_routeFailed.load() ||
            !std::isfinite(now) || now < m_start || !std::isfinite(positionCm) ||
            m_routePendingStations.size() >= 4096) return false;
        if (m_lastRouteStation && (now <= m_lastRouteStation->time ||
            (positionCm - m_lastRouteStation->positionCm) * m_route->signedStepCm <= 0.0))
            return false;
        m_lastRouteStation = RouteStation{now, positionCm};
        m_routePendingStations.push_back(*m_lastRouteStation);
        m_routePending.store(true);
        return true;
    }

    void recordAutoDecision(double now, const AutoDecision& decision) {
        if (state() != State::Recording) return;
        std::lock_guard<std::mutex> lock(m_mutex);
        if (state() != State::Recording
            || (decision.status == "DISABLED" && !m_lastAuto && m_trueCell.empty())) return;

        const bool changed = !m_lastAuto || decision.status != m_lastAuto->status
            || decision.candidate != m_lastAuto->candidate || decision.active != m_lastAuto->active
            || decision.useHeading != m_lastAuto->useHeading;
        if ((changed || now - m_lastAutoTime >= 0.2)
            && queueAutoEvent({now, "decision", m_trueCell, decision})) {
            m_lastAuto = decision;
            m_lastAutoTime = now;
        }
    }

    void service(double now, const std::string& link) {
        const auto current = state();
        if (current == State::Starting) open(now);
        if (current == State::Recording && m_autoPending.load()) flushAutoEvents();
        if (current == State::Recording && m_routePending.load()) flushRouteStations();
        if (current == State::Stopping) close(now, link, {});
    }

    void endStream(double now, const std::string& link, const std::string& reason) {
        setAvailable(false);
        if (state() == State::Starting) {
            m_summary = {};
            m_start = now;
        }
        if (state() != State::Idle) close(now, link, reason);
    }

    void write(const ZenImuData& imu, const SensorData& data, double arrival,
               bool useMag, int mapCell, const std::string& link,
               const MagEllipsoidCalib::Result* calibration = nullptr) {
        if (state() != State::Recording) return;
        if (m_route && (!calibration || !sameCalibration(m_route->calibration, *calibration))) {
            close(arrival, link, "Magnetometer calibration changed during route");
            return;
        }

        const double acc[3] = {data.acc[0], data.acc[1], data.acc[2]};
        const double raw[3] = {data.magUnc[0], data.magUnc[1], data.magUnc[2]};
        const double corrected[3] = {data.mag[0], data.mag[1], data.mag[2]};
        double roll, pitch, level[3];
        MagFieldMap::accToRollPitch(acc, roll, pitch);
        const double rawHeading = MagFieldMap::toLevel(raw, roll, pitch, level);
        const double compHeading = MagFieldMap::toLevel(corrected, roll, pitch, level);
        const double diff = compHeading - rawHeading;
        constexpr double toDegrees = 57.29577951308232;

        m_row.str({});
        m_row.clear();
        auto& row = m_row;
        row << std::fixed << std::setprecision(6)
            << imu.timestamp << '\t' << imu.frameCount << '\t'
            << imu.a[0] << '\t' << imu.a[1] << '\t' << imu.a[2] << '\t'
            << imu.g1[0] << '\t' << imu.g1[1] << '\t' << imu.g1[2] << '\t';
        if (m_fullStream) {
            row << imu.w[0] << '\t' << imu.w[1] << '\t' << imu.w[2] << '\t';
        } else {
            row << "\t\t\t";
        }
        row << raw[0] << '\t' << raw[1] << '\t' << raw[2] << '\t';
        if (m_fullStream) {
            row << imu.r[0] << '\t' << imu.r[1] << '\t' << imu.r[2] << '\t'
                << imu.q[0] << '\t' << imu.q[1] << '\t' << imu.q[2] << '\t' << imu.q[3] << '\t';
        } else {
            row << "\t\t\t\t\t\t\t";
        }
        row << data.fusedEuler[0] << '\t' << data.fusedEuler[1] << '\t' << data.fusedEuler[2] << '\t'
            << data.compEuler[0] << '\t' << data.compEuler[1] << '\t' << data.compEuler[2] << '\t';
        if (m_fullStream) {
            row << imu.linAcc[0] << '\t' << imu.linAcc[1] << '\t' << imu.linAcc[2] << '\t';
        } else {
            row << "\t\t\t";
        }
        row << data.ekfEuler[0] << '\t' << data.ekfEuler[1] << '\t' << data.ekfEuler[2] << '\t'
            << imu.b[0] << '\t' << imu.b[1] << '\t' << imu.b[2] << '\t'
            << imu.bRaw[0] << '\t' << imu.bRaw[1] << '\t' << imu.bRaw[2] << '\t'
            << arrival - m_start << '\t' << useMag << '\t' << mapCell << '\t'
            << (useMag ? corrected[0] : 0.0) << '\t' << (useMag ? corrected[1] : 0.0) << '\t'
            << (useMag ? corrected[2] : 0.0) << '\t' << rawHeading * toDegrees << '\t'
            << compHeading * toDegrees << '\t' << std::atan2(std::sin(diff), std::cos(diff)) * toDegrees << "\r\n";
        if (!writeUnicodeText(m_file, row.str())) {
            close(arrival, link, "Could not write IMU samples");
            return;
        }
        countFrame(imu, arrival);
    }

private:
    struct AutoEvent {
        double time;
        const char* kind;
        std::string trueCell;
        std::optional<AutoDecision> decision;
    };

    struct RouteStation {
        double time;
        double positionCm;
    };

    static bool sameCalibration(const MagEllipsoidCalib::Result& left, const MagEllipsoidCalib::Result& right) {
        return right.ok && left.fieldMag == right.fieldMag &&
            std::equal(left.center, left.center + 3, right.center) &&
            std::equal(left.M, left.M + 9, right.M);
    }

    static std::filesystem::path autoLogPath(const std::string& recordingPath) {
        const std::filesystem::path path(recordingPath);
        return path.parent_path() / (path.stem().string() + "_auto.txt");
    }

    static std::filesystem::path routeLogPath(const std::string& recordingPath) {
        auto path = std::filesystem::path(recordingPath);
        return path.replace_filename(path.stem().string() + "_route.txt");
    }

    void flushRouteStations() {
        std::vector<RouteStation> stations;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            stations.swap(m_routePendingStations);
            m_routePending.store(false);
        }
        if (stations.empty() || m_routeFailed.load()) return;
        if (!m_routeFile.is_open()) {
            const auto path = routeLogPath(m_summary.path);
            m_routeFile.clear();
            m_routeFile.open(path, std::ios::out | std::ios::binary);
            m_routeFile.write("\xFF\xFE", 2);
            if (!writeUnicodeText(m_routeFile,
                "HostElapsed(s)\tStation\tPosition(cm)\tRun\tStep(cm)\tFieldMag(uT)\tSamplingRate(Hz)\tCalibration\r\n")) {
                m_routeFailed.store(true);
                return;
            }
            m_summary.routePath = path.string();
            std::ostringstream calibration;
            calibration.imbue(std::locale::classic());
            calibration << std::setprecision(std::numeric_limits<double>::max_digits10)
                        << m_route->calibration.fieldMag;
            for (double value : m_route->calibration.center) calibration << ',' << value;
            for (double value : m_route->calibration.M) calibration << ',' << value;
            m_routeCalibration = calibration.str();
        }
        std::ostringstream rows;
        rows.imbue(std::locale::classic());
        rows << std::fixed << std::setprecision(6);
        auto count = m_summary.routeStations;
        for (const auto& station : stations) {
            rows << station.time - m_start << '\t' << ++count << '\t' << station.positionCm << '\t'
                 << (m_route->reference ? "reference" : "test") << '\t' << m_route->signedStepCm << '\t'
                 << m_route->calibration.fieldMag << '\t' << m_sampleRate << '\t' << m_routeCalibration << "\r\n";
        }
        if (writeUnicodeText(m_routeFile, rows.str()) && m_routeFile.flush()) {
            m_summary.routeStations = count;
        } else {
            m_routeFailed.store(true);
        }
    }

    bool queueAutoEvent(AutoEvent event) {
        if (m_autoEvents.size() >= 4096) {
            ++m_droppedAutoEvents;
            return false;
        }
        m_autoEvents.push_back(std::move(event));
        m_autoPending.store(true);
        return true;
    }

    void flushAutoEvents() {
        std::vector<AutoEvent> events;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            events.swap(m_autoEvents);
            m_autoPending.store(false);
        }
        if (events.empty() || m_autoFailed) return;
        if (!m_autoFile.is_open()) {
            m_autoFile.clear();
            const auto path = autoLogPath(m_summary.path);
            m_autoFile.open(path, std::ios::out | std::ios::binary);
            if (!m_autoFile) {
                m_autoFailed = true;
                return;
            }
            m_summary.autoPath = path.string();
            m_autoFile.write("\xFF\xFE", 2);
            m_autoFailed = !writeUnicodeText(m_autoFile,
                "HostElapsed(s)\tEvent\tTrueCell\tCandidateCell\tActiveCell\tStatus\tScore\tNext\tUseHeading\r\n");
        }
        std::ostringstream rows;
        rows.imbue(std::locale::classic());
        rows << std::fixed << std::setprecision(6);
        for (const auto& event : events) {
            rows << event.time - m_start << '\t' << event.kind << '\t' << event.trueCell << '\t';
            if (const auto& d = event.decision) {
                rows << d->candidate << '\t' << d->active << '\t' << d->status << '\t';
                if (d->score) rows << *d->score;
                rows << '\t';
                if (d->next) rows << *d->next;
                rows << '\t' << d->useHeading;
            } else {
                rows << "\t\t\t\t\t";
            }
            rows << "\r\n";
        }
        if (!m_autoFailed) m_autoFailed = !writeUnicodeText(m_autoFile, rows.str());
    }

    static bool writeUnicodeText(std::ofstream& file, const std::string& utf8) {
        // Excel opens UTF-16 LE tab-delimited text directly into separate columns.
        const int length = static_cast<int>(utf8.size());
        const int units = MultiByteToWideChar(CP_UTF8, 0, utf8.data(), length, nullptr, 0);
        if (units == 0) return false;
        std::wstring text(units, L'\0');
        if (MultiByteToWideChar(CP_UTF8, 0, utf8.data(), length, text.data(), units) != units)
            return false;
        return !!file.write(reinterpret_cast<const char*>(text.data()), units * sizeof(wchar_t));
    }

    void open(double now) {
        m_summary = {};
        m_start = now;
        m_file.clear();
        m_autoFailed = false;
        const auto wallTime = std::time(nullptr);
        std::tm localTime{};
        localtime_s(&localTime, &wallTime);
        char stem[64];
        std::strftime(stem, sizeof(stem), "imu_data_%Y%m%d_%H%M%S", &localTime);
        m_summary.path = std::string(stem) + ".txt";
        std::error_code error;
        for (unsigned suffix = 1; !error && (std::filesystem::exists(m_summary.path, error)
                 || (!error && std::filesystem::exists(autoLogPath(m_summary.path), error))
                 || (!error && std::filesystem::exists(routeLogPath(m_summary.path), error))); ++suffix)
            m_summary.path = std::string(stem) + "_" + std::to_string(suffix) + ".txt";
        if (!error) m_file.open(m_summary.path, std::ios::out | std::ios::binary);
        if (!m_file.is_open()) {
            close(now, {}, "Could not open recording file");
            return;
        }

        m_file.write("\xFF\xFE", 2);
        if (!writeUnicodeText(m_file,
            "Timestamp(s)\tFrameCount\t"
            "Accel_X(g)\tAccel_Y(g)\tAccel_Z(g)\t"
            "Gyro_X(deg/s)\tGyro_Y(deg/s)\tGyro_Z(deg/s)\t"
            "W_X(deg/s)\tW_Y(deg/s)\tW_Z(deg/s)\t"
            "MagUnit_X\tMagUnit_Y\tMagUnit_Z\t"
            "Euler_R(deg)\tEuler_P(deg)\tEuler_Y(deg)\t"
            "Quat_W\tQuat_X\tQuat_Y\tQuat_Z\t"
            "FusedEuler_R(deg)\tFusedEuler_P(deg)\tFusedEuler_Y(deg)\t"
            "CompEuler_R(deg)\tCompEuler_P(deg)\tCompEuler_Y(deg)\t"
            "LinAcc_X(g)\tLinAcc_Y(g)\tLinAcc_Z(g)\t"
            "EkfEuler_R(deg)\tEkfEuler_P(deg)\tEkfEuler_Y(deg)\t"
            "MagB_X(uT)\tMagB_Y(uT)\tMagB_Z(uT)\t"
            "MagBRaw_X(uT)\tMagBRaw_Y(uT)\tMagBRaw_Z(uT)\t"
            "HostElapsed(s)\tMagUpdateEnabled\tMapCellIndex\t"
            "FilterMag_X\tFilterMag_Y\tFilterMag_Z\t"
            "HeadingRaw(deg)\tHeadingComp(deg)\tHeadingCorrection(deg)\r\n")) {
            close(now, {}, "Could not write recording header");
            return;
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        m_trueCell.clear();
        m_autoMoving = false;
        m_lastAuto.reset();
        m_lastRouteStation.reset();
        m_droppedAutoEvents = 0;
        m_activePath = m_summary.path;
        m_row.imbue(std::locale::classic());
        m_state.store(State::Recording);
    }

    void countFrame(const ZenImuData& imu, double arrival) {
        if (m_summary.actual > 0) {
            const auto frames = static_cast<int64_t>(imu.frameCount) - m_previousFrame;
            const double sensorGap = imu.timestamp - m_previousSensorTime;
            m_summary.maxArrivalGap = std::max(m_summary.maxArrivalGap, arrival - m_previousArrival);
            // The SDK derives its timestamp from the raw counter. LPMS-B2 advances
            // four ticks per sample at 100 Hz and eight at 50 Hz.
            const double step = sensorGap > 0.0 ? frames / (sensorGap * m_sampleRate) : 0.0;
            const double rounded = std::round(step);
            if (frames > 0 && rounded >= 1.0 && rounded <= std::numeric_limits<int>::max()
                && std::abs(step - rounded) < 0.001) {
                const int stride = static_cast<int>(rounded);
                if (m_summary.frameStep == 0) m_summary.frameStep = stride;
                if (stride == m_summary.frameStep && frames % stride == 0) {
                    const auto missing = static_cast<uint64_t>(frames / stride - 1);
                    m_summary.missing += missing;
                    if (missing > 0) {
                        ++m_summary.missingBursts;
                        m_summary.longestMissingBurst = std::max(m_summary.longestMissingBurst, missing);
                    }
                    m_summary.maxSensorGap = std::max(m_summary.maxSensorGap, sensorGap);
                } else {
                    ++m_summary.discontinuities;
                }
            } else {
                ++m_summary.discontinuities;
            }
        } else {
            m_firstArrival = arrival;
        }
        ++m_summary.actual;
        m_previousFrame = imu.frameCount;
        m_previousSensorTime = imu.timestamp;
        m_previousArrival = arrival;
    }

    void close(double now, const std::string& link, const std::string& reason) {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_state.store(State::Stopping);
        }
        m_summary.status = reason;
        m_summary.duration = now - m_start;
        const double sampleSpan = m_previousArrival - m_firstArrival;
        if (m_summary.actual > 1 && sampleSpan > 0.0)
            m_summary.receivedRate = (m_summary.actual - 1) / sampleSpan;
        flushAutoEvents();
        flushRouteStations();
        if (m_routeFile.is_open()) {
            m_routeFile.close();
            if (!m_routeFile) m_routeFailed.store(true);
        }
        if (m_routeFailed.load()) {
            if (!m_summary.status.empty()) m_summary.status += " / ";
            m_summary.status += "Route log write failed";
        }
        if (m_autoFile.is_open()) {
            m_autoFile.close();
            if (!m_autoFile) m_autoFailed = true;
        }
        if (m_autoFailed || m_droppedAutoEvents != 0) {
            if (!m_summary.status.empty()) m_summary.status += " / ";
            m_summary.status += m_autoFailed ? "Auto-selection log write failed"
                                             : "Some auto-selection events were dropped";
        }
        if (m_file.is_open()) {
            std::ostringstream stats;
            stats.imbue(std::locale::classic());
            // A:E are available for labels to extend across when the TXT opens in Excel.
            constexpr const char* valueColumn = "\t\t\t\t\t";
            stats << "\r\n\r\n===== Data Acquisition Statistics =====\r\n"
                << "Link:" << valueColumn << link << "\r\n"
                << "Stream Profile:" << valueColumn << profileName(m_fullStream, m_lowPrecision) << "\r\n"
                << "Target Sampling Rate:" << valueColumn << m_sampleRate << " Hz\r\n"
                << "PC Time Duration:" << valueColumn << std::fixed << std::setprecision(4) << m_summary.duration << " sec\r\n"
                << "Actual Samples Collected:" << valueColumn << m_summary.actual << "\r\n"
                << "Received Rate (samples/s):" << valueColumn << m_summary.receivedRate << "\r\n"
                << "Frame Counter Step:" << valueColumn << m_summary.frameStep << "\r\n"
                << "Counter Discontinuities:" << valueColumn << m_summary.discontinuities << "\r\n"
                << "Largest Sensor Gap (s):" << valueColumn << m_summary.maxSensorGap << "\r\n"
                << "Largest Host Arrival Gap (s):" << valueColumn << m_summary.maxArrivalGap << "\r\n";
            if (m_summary.hasLossEstimate()) {
                stats << "Missing Samples:" << valueColumn << m_summary.missing << "\r\n"
                    << "Missing Sample Bursts:" << valueColumn << m_summary.missingBursts << "\r\n"
                    << "Longest Missing Burst (samples):" << valueColumn << m_summary.longestMissingBurst << "\r\n"
                    << "Frame Loss:" << valueColumn << std::setprecision(2) << m_summary.lossPercent() << " %\r\n";
            } else {
                stats << "Frame Loss:" << valueColumn << "unavailable\r\n";
            }
            if (!m_summary.autoPath.empty())
                stats << "Auto-selection log:" << valueColumn << m_summary.autoPath << "\r\n";
            if (!m_summary.routePath.empty())
                stats << "Route log:" << valueColumn << m_summary.routePath << "\r\n"
                      << "Route stations:" << valueColumn << m_summary.routeStations << "\r\n";
            if (m_routeFailed.load()) stats << "Route log error:" << valueColumn << "Write failed\r\n";
            if (m_droppedAutoEvents != 0)
                stats << "Dropped auto-selection events:" << valueColumn << m_droppedAutoEvents << "\r\n";
            if (m_autoFailed) stats << "Auto-selection log error:" << valueColumn << "Write failed\r\n";
            if (!reason.empty()) stats << "Stop Reason:" << valueColumn << reason << "\r\n";
            const bool statsWritten = writeUnicodeText(m_file, stats.str());
            m_file.close();
            if (!statsWritten || !m_file) {
                if (!m_summary.status.empty()) m_summary.status += " / ";
                m_summary.status += "Could not finalize recording file";
            }
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        m_activePath.clear();
        m_completed = std::move(m_summary);
        m_state.store(State::Idle);
    }

    const int m_sampleRate;
    const bool m_fullStream;
    const bool m_lowPrecision;
    std::atomic<State> m_state{State::Idle};
    mutable std::mutex m_mutex;
    bool m_available = false;
    std::string m_activePath;
    std::optional<Summary> m_completed;
    std::ofstream m_file;
    std::ostringstream m_row;
    std::ofstream m_autoFile;
    std::vector<AutoEvent> m_autoEvents;
    std::atomic<bool> m_autoPending{false};
    std::optional<AutoDecision> m_lastAuto;
    std::string m_trueCell;
    bool m_autoMoving = false;
    double m_lastAutoTime = 0.0;
    unsigned m_droppedAutoEvents = 0;
    bool m_autoFailed = false;
    std::optional<RouteConfig> m_route;
    std::optional<RouteStation> m_lastRouteStation;
    std::string m_routeCalibration;
    std::vector<RouteStation> m_routePendingStations;
    std::ofstream m_routeFile;
    std::atomic<bool> m_routePending{false};
    std::atomic<bool> m_routeFailed{false};
    Summary m_summary;
    double m_start = 0.0;
    double m_previousArrival = 0.0;
    double m_firstArrival = 0.0;
    double m_previousSensorTime = 0.0;
    int m_previousFrame = 0;
};
