import { readFileSync, writeFileSync, mkdirSync, realpathSync } from 'node:fs';
import { basename, dirname, join } from 'node:path';

const usage = 'node tools/route_1d.mjs --reference RUN_route.txt [--reference ...] --test RUN_route.txt [--test ...] --out DIRECTORY';
const axes = [
    ['MagUnit_X', 'MagUnit_Y', 'MagUnit_Z'],
    ['Accel_X(g)', 'Accel_Y(g)', 'Accel_Z(g)'],
    ['Gyro_X(deg/s)', 'Gyro_Y(deg/s)', 'Gyro_Z(deg/s)'],
];
const marker = '===== Data Acquisition Statistics =====';
const windowStart = 0.5;
const windowEnd = 1.5;
const sequenceLength = 3;
const positionTolerance = 1e-5;

function table(path, columns) {
    const bytes = readFileSync(path);
    const encoding = bytes[0] === 0xff && bytes[1] === 0xfe ? 'utf16le' : 'utf8';
    const lines = bytes.toString(encoding).replace(/^\uFEFF/, '').split(/\r?\n/);
    const header = lines.shift().split('\t');
    const indices = columns.map(column => {
        const index = header.indexOf(column);
        if (index === -1) throw new Error(`${path}: missing column ${column}`);
        return index;
    });
    const footer = lines.indexOf(marker);
    const rows = (footer === -1 ? lines : lines.slice(0, footer))
        .filter(line => line.trim())
        .map(line => {
            const fields = line.split('\t');
            if (fields.length !== header.length) throw new Error(`${path}: incomplete row`);
            return indices.map(index => fields[index]);
        });
    const summary = new Map();
    if (footer !== -1) {
        for (const line of lines.slice(footer + 1)) {
            const [label, ...values] = line.split('\t');
            summary.set(label, values.find(value => value !== '') ?? '');
        }
    }
    return { rows, summary };
}

function number(text) {
    const value = Number(text);
    if (text.trim() === '' || !Number.isFinite(value)) throw new Error(`Invalid numeric field: ${text}`);
    return value;
}

function median(values) {
    const sorted = [...values].sort((left, right) => left - right);
    const mid = Math.floor(sorted.length / 2);
    return sorted.length % 2 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2;
}

function readRun(routePath, kind) {
    if (!routePath.endsWith('_route.txt')) throw new Error(`${routePath}: expected a _route.txt file`);
    const imuPath = routePath.slice(0, -'_route.txt'.length) + '.txt';
    const stations = table(routePath, [
        'HostElapsed(s)', 'Station', 'Position(cm)', 'Run', 'Step(cm)', 'FieldMag(uT)', 'SamplingRate(Hz)', 'Calibration',
    ]).rows.map(([time, id, position, run, step, scale, rate, calibration]) => ({
        time: number(time), id: number(id), position: number(position), run,
        step: number(step), scale: number(scale), rate: number(rate), calibration,
    }));
    if (!stations.length) throw new Error(`${routePath}: no marked stations`);
    const { step, scale, rate, calibration } = stations[0];
    if (step === 0 || scale <= 0 || rate <= 0 || !calibration)
        throw new Error(`${routePath}: invalid route metadata`);
    for (const [index, station] of stations.entries()) {
        const previous = stations[index - 1];
        if (station.run !== kind || station.id !== index + 1 || station.step !== step ||
            station.scale !== scale || station.rate !== rate || station.calibration !== calibration || station.time < 0)
            throw new Error(`${routePath}: inconsistent route metadata or wrong run type at station ${station.id}`);
        if (previous && (station.time <= previous.time ||
            Math.abs(station.position - previous.position - step) > positionTolerance))
            throw new Error(`${routePath}: skipped, irregular, or out-of-order mark at station ${station.id}`);
    }

    const { rows, summary } = table(imuPath, ['HostElapsed(s)', 'FrameCount', ...axes.flat()]);
    if (!summary.has('Actual Samples Collected:') || Number(summary.get('Actual Samples Collected:')) !== rows.length)
        throw new Error(`${imuPath}: incomplete main log`);
    if (summary.get('Route log error:') || Number(summary.get('Route stations:')) !== stations.length)
        throw new Error(`${imuPath}: incomplete or mismatched station log`);
    if (Number.parseFloat(summary.get('Target Sampling Rate:')) !== rate)
        throw new Error(`${imuPath}: sampling rate does not match station log`);
    const samples = rows.map(row => {
        const [time, frame, ...values] = row.map(number);
        const mag = Math.hypot(...values.slice(0, 3)) * scale;
        const accel = Math.hypot(...values.slice(3, 6));
        const gyro = Math.hypot(...values.slice(6));
        return { time, frame, mag, still: accel >= 0.85 && accel <= 1.15 && gyro <= 5 };
    });
    if (samples.some((sample, i) => i > 0 && sample.time < samples[i - 1].time))
        throw new Error(`${imuPath}: sample times are out of order`);
    const stride = Number(summary.get('Frame Counter Step:'));
    const minimumSamples = Math.ceil(rate * (windowEnd - windowStart) * 0.8);
    let cursor = 0;
    for (const [index, station] of stations.entries()) {
        const start = station.time + windowStart;
        const end = station.time + windowEnd;
        const nextMark = stations[index + 1]?.time ?? Infinity;
        while (cursor < samples.length && samples[cursor].time < start) cursor++;
        const segment = [];
        while (cursor < samples.length && samples[cursor].time < Math.min(end, nextMark)) {
            segment.push(samples[cursor++]);
        }
        const valid = segment.filter(sample => sample.still && sample.mag > 0);
        station.samples = segment.length;
        station.stillSamples = valid.length;
        station.quality = 'ok';
        if (nextMark < end || (samples.at(-1)?.time ?? 0) < end) station.quality = 'short_window';
        else if (segment.length < minimumSamples) station.quality = 'few_samples';
        else if (valid.length < minimumSamples) station.quality = 'not_still';
        else if (!stride || segment.some((sample, i) => i > 0 && sample.frame - segment[i - 1].frame !== stride))
            station.quality = 'frame_gap';
        if (station.quality === 'ok') station.mag = median(valid.map(sample => sample.mag));
    }
    return { file: basename(routePath), step, calibration, rate, stations, stopReason: summary.get('Stop Reason:') ?? '' };
}

function mapFeature(position, map) {
    return map.find(point => Math.abs(point.position - position) <= positionTolerance)?.mag;
}

function match(observations, signedStep, map) {
    const scores = [];
    for (const { position } of map) {
        const errors = observations.map((mag, i) => {
            const lookup = position - (observations.length - 1 - i) * signedStep;
            return mag - mapFeature(lookup, map);
        });
        if (errors.some(error => !Number.isFinite(error))) continue;
        scores.push({ position, score: Math.hypot(...errors) / Math.sqrt(errors.length) });
    }
    scores.sort((left, right) => left.score - right.score);
    if (!scores.length) return { status: 'no_candidate' };
    const [best, next] = scores;
    const margin = next ? next.score - best.score : null;
    if (margin !== null && margin <= 1e-9) return { status: 'tie', score: best.score, margin };
    return { status: 'estimated', ...best, margin };
}

function evaluate(run, map) {
    let observations = [];
    return run.stations.map(station => {
        if (station.quality !== 'ok') {
            observations = [];
            return { ...station, single: { status: station.quality }, sequence: { status: station.quality } };
        }
        observations.push(station.mag);
        if (observations.length > sequenceLength) observations.shift();
        const single = match([station.mag], run.step, map);
        const sequence = observations.length === sequenceLength
            ? match(observations, run.step, map) : { status: 'warming_up' };
        return { ...station, single, sequence };
    });
}

function metrics(rows, method, step) {
    const estimates = rows.filter(row => row[method].status === 'estimated');
    const errors = estimates.map(row => Math.abs(row[method].position - row.position));
    const firstCorrect = estimates.find(row => Math.abs(row[method].position - row.position) <= positionTolerance);
    return {
        stations: rows.length, estimated: estimates.length,
        correct: errors.filter(error => error <= positionTolerance).length,
        missingEstimate: rows.length - estimates.length,
        meanAbsoluteErrorCm: errors.length ? errors.reduce((sum, error) => sum + error, 0) / errors.length : null,
        firstCorrectDistanceCm: firstCorrect ? (firstCorrect.id - 1) * Math.abs(step) : null,
    };
}

function writeTsv(path, header, rows) {
    const encode = value => {
        const text = String(value ?? '');
        return /[\t\r\n"]/.test(text) ? '"' + text.replaceAll('"', '""') + '"' : text;
    };
    const text = [header, ...rows].map(row => row.map(encode).join('\t')).join('\r\n') + '\r\n';
    writeFileSync(path, '\uFEFF' + text, 'utf16le');
}

function main(args) {
    if (args.length === 1 && args[0] === '--help') {
        console.log(usage);
        return;
    }
    const paths = { reference: [], test: [] };
    let out;
    for (let i = 0; i < args.length; i += 2) {
        const [option, value] = args.slice(i, i + 2);
        if (!value || value.startsWith('--')) throw new Error(usage);
        if (option === '--reference') paths.reference.push(realpathSync(value));
        else if (option === '--test') paths.test.push(realpathSync(value));
        else if (option === '--out' && !out) out = value;
        else throw new Error(usage);
    }
    const allPaths = [...paths.reference, ...paths.test];
    if (!out || !paths.reference.length || !paths.test.length) throw new Error(usage);
    if (new Set(allPaths).size !== allPaths.length) throw new Error('Each run must be supplied only once.');
    const reference = paths.reference.map(path => readRun(path, 'reference'));
    const test = paths.test.map(path => readRun(path, 'test'));
    const baseline = reference[0];
    const grid = new Map();
    for (const run of [...reference, ...test]) {
        if (Math.abs(Math.abs(run.step) - Math.abs(baseline.step)) > positionTolerance ||
            run.rate !== baseline.rate || run.calibration !== baseline.calibration)
            throw new Error(`${run.file}: spacing, sampling rate, and calibration must match the reference.`);
        if (run.stations.some(station => {
            const position = (station.position - baseline.stations[0].position) / Math.abs(baseline.step);
            return Math.abs(position - Math.round(position)) * Math.abs(baseline.step) > positionTolerance;
        })) throw new Error(`${run.file}: positions do not use the reference grid.`);
    }
    for (const run of reference) {
        for (const station of run.stations) {
            if (station.quality !== 'ok') continue;
            const index = Math.round((station.position - baseline.stations[0].position) / Math.abs(baseline.step));
            if (!grid.has(index)) grid.set(index, []);
            grid.get(index).push(station.mag);
        }
    }
    const map = [...grid].map(([index, values]) => ({
        position: baseline.stations[0].position + index * Math.abs(baseline.step),
        mag: median(values), count: values.length,
    })).sort((left, right) => left.position - right.position);
    if (!map.some(({ position }) => [1, 2].every(i =>
        mapFeature(position + i * Math.abs(baseline.step), map) !== undefined)))
        throw new Error('The reference needs at least three consecutive valid stations.');

    mkdirSync(dirname(out), { recursive: true });
    mkdirSync(out);
    writeTsv(join(out, 'reference_map.tsv'), ['Position(cm)', 'FieldMag(uT)', 'ReferenceRuns'],
        map.map(point => [point.position, point.mag, point.count]));
    writeTsv(join(out, 'reference_stations.tsv'),
        ['Run', 'Station', 'Position(cm)', 'HostElapsed(s)', 'Samples', 'StillSamples', 'Quality', 'FieldMag(uT)'],
        reference.flatMap(run => run.stations.map(row =>
            [run.file, row.id, row.position, row.time, row.samples, row.stillSamples, row.quality, row.mag])));
    const results = test.map(run => ({ run, rows: evaluate(run, map) }));
    writeTsv(join(out, 'test_stations.tsv'), [
        'Run', 'Station', 'Position(cm)', 'HostElapsed(s)', 'Samples', 'StillSamples', 'Quality', 'FieldMag(uT)',
        'Single(cm)', 'SingleStatus', 'SingleScore(uT)', 'SingleMargin(uT)',
        'Sequence(cm)', 'SequenceStatus', 'SequenceScore(uT)', 'SequenceMargin(uT)',
    ], results.flatMap(({ run, rows }) => rows.map(row => [
        run.file, row.id, row.position, row.time, row.samples, row.stillSamples, row.quality, row.mag,
        row.single.position, row.single.status, row.single.score, row.single.margin,
        row.sequence.position, row.sequence.status, row.sequence.score, row.sequence.margin,
    ])));
    const summary = results.map(({ run, rows }) => {
        const comparable = rows.filter(row => row.quality === 'ok' && row.sequence.status !== 'warming_up');
        return { file: run.file, stopReason: run.stopReason,
            single: metrics(rows, 'single', run.step), sequence: metrics(rows, 'sequence', run.step),
            afterWarmup: {
                single: metrics(comparable, 'single', run.step), sequence: metrics(comparable, 'sequence', run.step),
            },
        };
    });
    writeFileSync(join(out, 'summary.json'), JSON.stringify({
        sequenceLength, windowSecondsAfterMark: [windowStart, windowEnd], minimumCoverage: 0.8,
        reference: reference.map(({ file, stopReason }) => ({ file, stopReason })), test: summary,
    }, null, 2) + '\n');
    console.log(`Wrote ${map.length} reference stations and ${test.length} test run(s) to ${out}`);
}

try {
    main(process.argv.slice(2));
} catch (error) {
    console.error(error.message);
    process.exitCode = 1;
}
