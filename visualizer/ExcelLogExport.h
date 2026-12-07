#pragma once

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

// Excel XML Spreadsheet format. Export from a closed TSV so acquisition does no extra I/O.
inline std::string exportImuLogForExcel(const std::filesystem::path& source) {
    std::ifstream input(source, std::ios::binary);
    char bom[2]{};
    input.read(bom, sizeof bom);
    const bool unicode = std::string_view(bom, sizeof bom) == "\xFF\xFE";
    if (!unicode) {
        input.clear();
        input.seekg(0);
    }
    const auto readLine = [&](std::string& line) -> bool {
        if (!unicode) return static_cast<bool>(std::getline(input, line));
        std::wstring wide;
        wchar_t unit;
        while (input.read(reinterpret_cast<char*>(&unit), sizeof unit) && unit != L'\n')
            wide.push_back(unit);
        if (!input && (wide.empty() || input.gcount() != 0)) {
            if (input.gcount() != 0) input.setstate(std::ios::badbit);
            return false;
        }
        line.clear();
        if (wide.empty()) return true;
        const int units = static_cast<int>(wide.size());
        const int bytes = WideCharToMultiByte(CP_UTF8, 0, wide.data(), units, nullptr, 0, nullptr, nullptr);
        line.resize(bytes);
        return bytes > 0 &&
            WideCharToMultiByte(CP_UTF8, 0, wide.data(), units, line.data(), bytes, nullptr, nullptr) == bytes;
    };
    std::string line;
    if (!readLine(line)) return "Cannot read the recording.";
    if (line.compare(0, 3, "\xEF\xBB\xBF") == 0) line.erase(0, 3);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.find("Timestamp(s)\tFrameCount\t") != 0) return "Unrecognized recording header.";

    auto split = [](const std::string& row) {
        std::vector<std::string_view> fields;
        std::string_view remaining(row);
        for (size_t tab; (tab = remaining.find('\t')) != std::string_view::npos;) {
            fields.push_back(remaining.substr(0, tab));
            remaining.remove_prefix(tab + 1);
        }
        fields.push_back(remaining);
        return fields;
    };
    const std::string header = line;
    const auto headings = split(header);
    auto target = source;
    target.replace_extension(".xml");
    if (std::filesystem::exists(target)) {
        // Re-export without overwriting a spreadsheet that may have been edited.
        for (unsigned i = 1; std::filesystem::exists(target); ++i)
            target.replace_filename(source.stem().wstring() + L"_excel_" + std::to_wstring(i) + L".xml");
    }
    std::ofstream book(target, std::ios::binary);
    if (!book) return "Cannot create the Excel export.";

    auto cell = [&](std::string_view value, bool isNumber = false) {
        if (value.empty()) {
            book << "<Cell/>";
            return;
        }
        book << (isNumber ? "<Cell><Data ss:Type=\"Number\">" : "<Cell><Data ss:Type=\"String\">");
        for (const char ch : value) {
            if (ch == '&') book << "&amp;";
            else if (ch == '<') book << "&lt;";
            else if (ch == '>') book << "&gt;";
            else book.put(ch);
        }
        book << "</Data></Cell>";
    };
    auto endSheet = [&](bool freeze) {
        book << "</Table>";
        if (freeze) {
            book << "<WorksheetOptions xmlns=\"urn:schemas-microsoft-com:office:excel\">"
                 << "<FreezePanes/><FrozenNoSplit/><SplitHorizontal>1</SplitHorizontal>"
                 << "<TopRowBottomPane>1</TopRowBottomPane><ActivePane>2</ActivePane></WorksheetOptions>";
        }
        book << "</Worksheet>\n";
    };

    book << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<?mso-application progid=\"Excel.Sheet\"?>\n"
         << "<Workbook xmlns=\"urn:schemas-microsoft-com:office:spreadsheet\""
         << " xmlns:ss=\"urn:schemas-microsoft-com:office:spreadsheet\">"
         << "<Styles><Style ss:ID=\"Header\"><Font ss:Bold=\"1\"/>"
         << "<Interior ss:Color=\"#DBE5EF\" ss:Pattern=\"Solid\"/></Style></Styles>\n";
    constexpr unsigned rowsPerSheet = 60000;
    unsigned index = 0;
    auto startData = [&] {
        book << "<Worksheet ss:Name=\"IMU " << ++index << "\"><Table ss:DefaultRowHeight=\"16\">";
        for (auto name : headings)
            book << "<Column ss:Width=\"" << std::max<size_t>(93, 16 + 7 * name.size()) << "\"/>";
        book << "<Row ss:Height=\"21\" ss:StyleID=\"Header\">";
        for (auto name : headings) cell(name);
        book << "</Row>\n";
    };
    startData();
    unsigned count = 0;
    bool statistics = false;
    std::vector<std::string> summaryRows;
    while (book && readLine(line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        if (line == "===== Data Acquisition Statistics =====") {
            statistics = true;
            continue;
        }
        if (statistics) {
            if (line.find('\t') != std::string::npos) summaryRows.push_back(line);
            continue;
        }
        const auto fields = split(line);
        if (fields.size() != headings.size()) {
            book.close();
            std::filesystem::remove(target);
            return "Recording has an incomplete data row. The TSV is unchanged.";
        }
        if (count == rowsPerSheet) {
            endSheet(true);
            startData();
            count = 0;
        }
        book << "<Row>";
        for (auto value : fields) {
            const bool number = !value.empty() && value.find_first_not_of("0123456789.eE+-") == std::string_view::npos;
            cell(value, number);
        }
        book << "</Row>\n";
        ++count;
    }
    endSheet(true);

    if (!summaryRows.empty()) {
        book << "<Worksheet ss:Name=\"Recording summary\"><Table ss:DefaultRowHeight=\"16\">"
             << "<Column ss:Width=\"210\"/><Column ss:Width=\"160\"/>"
             << "<Row ss:Height=\"21\" ss:StyleID=\"Header\">";
        cell("Statistic");
        cell("Value");
        book << "</Row>\n";
        for (const auto& row : summaryRows) {
            const std::string_view entry(row);
            const auto labelEnd = entry.find('\t');
            const auto valueStart = entry.find_first_not_of('\t', labelEnd);
            book << "<Row>";
            cell(entry.substr(0, labelEnd));
            cell(valueStart == std::string_view::npos ? std::string_view{} : entry.substr(valueStart));
            book << "</Row>\n";
        }
        endSheet(false);
    }
    book << "</Workbook>\n";
    book.close();
    if (!book || input.bad()) {
        std::filesystem::remove(target);
        return "Excel export did not complete.";
    }
    return "Excel file: " + target.u8string();
}
