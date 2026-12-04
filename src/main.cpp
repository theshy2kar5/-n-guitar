#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <driver/i2s.h>
#include <arduinoFFT.h>
#include <math.h>

// ============================================================
// WIFI
// ============================================================
const char* ssid = "Micael";
const char* password = "21382005";

// ============================================================
// INMP441 I2S
// ============================================================
#define I2S_PORT I2S_NUM_0

#define I2S_WS  15
#define I2S_SCK 2
#define I2S_SD  4

// ============================================================
// FFT pitch detection
// ============================================================
#define SAMPLING_FREQUENCY 8192
#define FFT_SAMPLES 4096

#define MIN_FREQUENCY 60.0
#define MAX_FREQUENCY 1200.0
// Amplitude values are measured after shifting each I2S sample right by 14 bits.
// Both checks must pass: the peak rejects very quiet frames, while RMS rejects
// isolated transients that would otherwise look like a valid signal.
#define MIN_SIGNAL_PEAK_AMPLITUDE 500.0f
#define MIN_SIGNAL_RMS_AMPLITUDE 350.0f
#define HOLD_MS 1000
#define NOTE_STABILITY_FRAMES 3
#define YIN_THRESHOLD 0.15f
#define YIN_MAX_DIFFERENCE 0.25f
#define FREQUENCY_SMOOTHING 0.35
#define OCTAVE_FUNDAMENTAL_RATIO 0.15

float vReal[FFT_SAMPLES];
float vImag[FFT_SAMPLES];
int32_t i2sBuffer[FFT_SAMPLES];
float yinDifference[FFT_SAMPLES / 2 + 1];
ArduinoFFT<float> FFT(vReal, vImag, FFT_SAMPLES, SAMPLING_FREQUENCY);

// ============================================================
// WEB SERVER
// ============================================================
WebServer server(80);

struct TunerTelemetry {
    bool signal;
    char note[4];
    char status[10];
    double frequency;
    double target;
    double cents;
    float peak;
    float rms;
};

TunerTelemetry latestTelemetry = {
    false, "--", "NO SIGNAL", 0.0, 0.0, 0.0, 0.0f, 0.0f
};
portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;

// ============================================================
// TUNER DATA
// ============================================================
const char* detectedNote = "--";
const char* tunerStatus = "NO SIGNAL";

double detectedFrequency = 0.0;
double targetFrequency = 0.0;
double cents = 0.0;
float signalPeak = 0.0f;
float signalRms = 0.0f;
double smoothFreq = 0.0;

bool signalDetected = false;
bool i2sReady = false;
uint8_t noteStableCount = 0;
int stableNoteIndex = -1;
int pendingNoteIndex = -1;

void publishTelemetry()
{
    TunerTelemetry telemetry = {};
    telemetry.signal = signalDetected;
    snprintf(telemetry.note, sizeof(telemetry.note), "%s", detectedNote);
    snprintf(telemetry.status, sizeof(telemetry.status), "%s", tunerStatus);
    telemetry.frequency = detectedFrequency;
    telemetry.target = targetFrequency;
    telemetry.cents = cents;
    telemetry.peak = signalPeak;
    telemetry.rms = signalRms;

    portENTER_CRITICAL(&telemetryMux);
    latestTelemetry = telemetry;
    portEXIT_CRITICAL(&telemetryMux);
}

// ============================================================
// CHROMATIC NOTE TABLE C2 -> B5
// ============================================================
struct NoteInfo {
    const char* name;
    double frequency;
};

const NoteInfo notes[] = {
    {"C2", 65.4064}, {"C#2", 69.2957}, {"D2", 73.4162},
    {"D#2", 77.7817}, {"E2", 82.4069}, {"F2", 87.3071},
    {"F#2", 92.4986}, {"G2", 97.9989}, {"G#2", 103.8262},
    {"A2", 110.0000}, {"A#2", 116.5409}, {"B2", 123.4708},

    {"C3", 130.8128}, {"C#3", 138.5913}, {"D3", 146.8324},
    {"D#3", 155.5635}, {"E3", 164.8138}, {"F3", 174.6141},
    {"F#3", 184.9972}, {"G3", 195.9977}, {"G#3", 207.6523},
    {"A3", 220.0000}, {"A#3", 233.0819}, {"B3", 246.9417},

    {"C4", 261.6256}, {"C#4", 277.1826}, {"D4", 293.6648},
    {"D#4", 311.1270}, {"E4", 329.6276}, {"F4", 349.2282},
    {"F#4", 369.9944}, {"G4", 391.9954}, {"G#4", 415.3047},
    {"A4", 440.0000}, {"A#4", 466.1638}, {"B4", 493.8833},

    {"C5", 523.2511}, {"C#5", 554.3653}, {"D5", 587.3295},
    {"D#5", 622.2540}, {"E5", 659.2551}, {"F5", 698.4565},
    {"F#5", 739.9888}, {"G5", 783.9909}, {"G#5", 830.6094},
    {"A5", 880.0000}, {"A#5", 932.3275}, {"B5", 987.7666}
};

const int NOTE_COUNT = sizeof(notes) / sizeof(notes[0]);

// ============================================================
// WEB PAGE
// ============================================================
const char MAIN_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP32 Chromatic Guitar Tuner</title>

<style>
* {
    box-sizing: border-box;
}

body {
    margin: 0;
    min-height: 100vh;
    display: flex;
    justify-content: center;
    align-items: center;
    font-family: Arial, Helvetica, sans-serif;
    color: white;
    background: linear-gradient(135deg, #0f172a, #111827, #020617);
}

.container {
    width: 95%;
    max-width: 900px;
}

.header {
    text-align: center;
    margin-bottom: 20px;
}

.header h1 {
    margin: 0;
    font-size: 32px;
}

.header p {
    color: #94a3b8;
    margin-top: 8px;
}

.card {
    background: rgba(15, 23, 42, 0.95);
    border: 1px solid #334155;
    border-radius: 20px;
    padding: 30px;
    box-shadow: 0 20px 50px rgba(0,0,0,0.4);
}

.note {
    text-align: center;
    font-size: 100px;
    font-weight: bold;
    margin-top: 5px;
}

.status {
    text-align: center;
    font-size: 28px;
    font-weight: bold;
    margin: 10px 0 30px;
}

.status.low { color: #60a5fa; }
.status.ok { color: #4ade80; }
.status.high { color: #f87171; }
.status.none { color: #94a3b8; }

.info-grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 15px;
}

.info {
    background: #1e293b;
    border-radius: 14px;
    padding: 20px;
    text-align: center;
}

.info-title {
    color: #94a3b8;
    font-size: 14px;
    margin-bottom: 10px;
}

.info-value {
    font-size: 25px;
    font-weight: bold;
}

.meter {
    margin-top: 35px;
}

.meter-scale {
    display: flex;
    justify-content: space-between;
    color: #94a3b8;
    font-size: 13px;
    margin-bottom: 8px;
}

.meter-bar {
    position: relative;
    height: 22px;
    border-radius: 20px;
    background: linear-gradient(
        to right,
        #2563eb 0%,
        #38bdf8 35%,
        #22c55e 45%,
        #22c55e 55%,
        #facc15 65%,
        #ef4444 100%
    );
}

.center-line {
    position: absolute;
    top: -8px;
    left: 50%;
    width: 4px;
    height: 38px;
    background: white;
    transform: translateX(-50%);
    border-radius: 4px;
}

.needle {
    position: absolute;
    top: -12px;
    width: 4px;
    height: 46px;
    background: white;
    box-shadow: 0 0 10px rgba(255,255,255,0.8);
    left: 50%;
    transform: translateX(-50%);
    transition: left 0.15s ease;
}

.labels {
    display: flex;
    justify-content: space-between;
    margin-top: 10px;
    font-size: 13px;
    color: #94a3b8;
}

.connection {
    text-align: center;
    margin-top: 25px;
    color: #64748b;
    font-size: 13px;
}

@media(max-width: 600px) {
    .card {
        padding: 20px;
    }

    .note {
        font-size: 70px;
    }

    .status {
        font-size: 22px;
    }

    .info-grid {
        grid-template-columns: 1fr;
    }
}
</style>
</head>

<body>

<div class="container">

    <div class="header">
        <h1>🎸 ESP32 Chromatic Tuner</h1>
        <p>INMP441 + I2S + FFT</p>
    </div>

    <div class="card">

        <div id="note" class="note">--</div>

        <div id="status" class="status none">
            NO SIGNAL
        </div>

        <div class="info-grid">

            <div class="info">
                <div class="info-title">Tần số đo được</div>
                <div id="frequency" class="info-value">-- Hz</div>
            </div>

            <div class="info">
                <div class="info-title">Tần số chuẩn</div>
                <div id="target" class="info-value">-- Hz</div>
            </div>

            <div class="info">
                <div class="info-title">Độ lệch</div>
                <div id="cents" class="info-value">-- cents</div>
            </div>

        </div>

        <div class="meter">

            <div class="meter-scale">
                <span>-50</span>
                <span>-25</span>
                <span>0</span>
                <span>+25</span>
                <span>+50</span>
            </div>

            <div class="meter-bar">
                <div class="center-line"></div>
                <div id="needle" class="needle"></div>
            </div>

            <div class="labels">
                <span>♭ TOO LOW</span>
                <span>IN TUNE</span>
                <span>♯ TOO HIGH</span>
            </div>

        </div>

        <div id="connection" class="connection">
            Đang kết nối ESP32...
        </div>

    </div>
</div>

<script>
let busy = false;

function updateData() {
    if (busy) return;
    busy = true;

    fetch('/api/data', { cache: 'no-store' })
    .then(response => response.json())
    .then(data => {

        const note = document.getElementById("note");
        const status = document.getElementById("status");
        const frequency = document.getElementById("frequency");
        const target = document.getElementById("target");
        const cents = document.getElementById("cents");
        const needle = document.getElementById("needle");
        const connection = document.getElementById("connection");

        connection.innerHTML = "● ESP32 ONLINE";

        if (!data.signal) {

            note.innerHTML = "--";
            status.innerHTML = "NO SIGNAL";
            status.className = "status none";
            frequency.innerHTML = "-- Hz";
            target.innerHTML = "-- Hz";
            cents.innerHTML = "-- cents";
            needle.style.left = "50%";

            return;
        }

        note.innerHTML = data.note;

        frequency.innerHTML =
            data.frequency.toFixed(2) + " Hz";

        target.innerHTML =
            data.target.toFixed(2) + " Hz";

        if (data.cents > 0) {
            cents.innerHTML =
                "+" + data.cents.toFixed(1) + " cents";
        } else {
            cents.innerHTML =
                data.cents.toFixed(1) + " cents";
        }

        if (data.status === "LOW") {

            status.innerHTML = "♭ TOO LOW";
            status.className = "status low";

        } else if (data.status === "HIGH") {

            status.innerHTML = "♯ TOO HIGH";
            status.className = "status high";

        } else {

            status.innerHTML = "✓ IN TUNE";
            status.className = "status ok";
        }

        let position = 50 + (data.cents / 50) * 50;

        if (position < 0) position = 0;
        if (position > 100) position = 100;

        needle.style.left = position + "%";

    })
    .catch(error => {

        document.getElementById("connection").innerHTML =
            "● MẤT KẾT NỐI";
    })
    .finally(() => {
        busy = false;
    });
}

setInterval(updateData, 200);
updateData();
</script>

</body>
</html>
)rawliteral";

// ============================================================
// I2S SETUP
// ============================================================
bool setupI2S()
{
    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate = SAMPLING_FREQUENCY,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 8,
        .dma_buf_len = 512,
        .use_apll = false,
        .tx_desc_auto_clear = false,
        .fixed_mclk = 0
    };

    i2s_pin_config_t pin_config = {
        .bck_io_num = I2S_SCK,
        .ws_io_num = I2S_WS,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num = I2S_SD
    };

    esp_err_t result = i2s_driver_install(
        I2S_PORT,
        &i2s_config,
        0,
        NULL
    );

    if (result != ESP_OK)
    {
        Serial.printf("I2S driver install failed: %d\n", result);
        return false;
    }

    result = i2s_set_pin(
        I2S_PORT,
        &pin_config
    );

    if (result != ESP_OK)
    {
        Serial.printf("I2S pin setup failed: %d\n", result);
        i2s_driver_uninstall(I2S_PORT);
        return false;
    }

    i2s_zero_dma_buffer(I2S_PORT);
    return true;
}

// ============================================================
// CLEAR RESULT
// ============================================================
void clearResult()
{
    signalDetected = false;
    detectedFrequency = 0.0;
    targetFrequency = 0.0;
    cents = 0.0;
    signalPeak = 0.0f;
    signalRms = 0.0f;
    smoothFreq = 0.0;
    noteStableCount = 0;
    stableNoteIndex = -1;
    pendingNoteIndex = -1;
    detectedNote = "--";
    tunerStatus = "NO SIGNAL";
    publishTelemetry();
}

// ============================================================
// FIND NEAREST NOTE
// ============================================================
int findNearestNote(double frequency)
{
    int bestIndex = 0;
    double bestDifference = fabs(frequency - notes[0].frequency);

    for (int i = 1; i < NOTE_COUNT; i++)
    {
        double difference = fabs(frequency - notes[i].frequency);
        if (difference < bestDifference)
        {
            bestDifference = difference;
            bestIndex = i;
        }
    }

    return bestIndex;
}

// ============================================================
// YIN AUTOCORRELATION PITCH ESTIMATE
// ============================================================
bool estimateAutocorrelationFrequency(double* frequency)
{
    const int minLag = (int)ceil(SAMPLING_FREQUENCY / MAX_FREQUENCY);
    const int maxLag = min(
        FFT_SAMPLES / 2,
        (int)(SAMPLING_FREQUENCY / MIN_FREQUENCY)
    );
    const int comparisonLength = FFT_SAMPLES - maxLag;

    if (minLag < 2 || maxLag <= minLag || comparisonLength <= 0)
        return false;

    yinDifference[0] = 1.0f;
    float cumulativeDifference = 0.0f;

    for (int lag = 1; lag <= maxLag; lag++)
    {
        float difference = 0.0f;
        for (int i = 0; i < comparisonLength; i++)
        {
            const float delta = vReal[i] - vReal[i + lag];
            difference += delta * delta;
        }

        cumulativeDifference += difference;
        yinDifference[lag] = cumulativeDifference > 0.0f
            ? difference * lag / cumulativeDifference
            : 1.0f;
    }

    int selectedLag = -1;
    for (int lag = minLag; lag <= maxLag; lag++)
    {
        if (yinDifference[lag] < YIN_THRESHOLD)
        {
            while (lag < maxLag && yinDifference[lag + 1] < yinDifference[lag])
                lag++;
            selectedLag = lag;
            break;
        }
    }

    if (selectedLag < 0)
    {
        float bestDifference = YIN_MAX_DIFFERENCE;
        for (int lag = minLag; lag <= maxLag; lag++)
        {
            if (yinDifference[lag] < bestDifference)
            {
                bestDifference = yinDifference[lag];
                selectedLag = lag;
            }
        }
    }

    if (selectedLag < 0 || yinDifference[selectedLag] > YIN_MAX_DIFFERENCE)
        return false;

    float refinedLag = (float)selectedLag;
    if (selectedLag > minLag && selectedLag < maxLag)
    {
        const float left = yinDifference[selectedLag - 1];
        const float center = yinDifference[selectedLag];
        const float right = yinDifference[selectedLag + 1];
        const float curvature = left - 2.0f * center + right;

        if (fabsf(curvature) > 1e-9f)
        {
            refinedLag += 0.5f * (left - right) / curvature;
        }
    }

    if (refinedLag <= 0.0f)
        return false;

    *frequency = SAMPLING_FREQUENCY / refinedLag;
    return isfinite(*frequency) &&
        *frequency >= MIN_FREQUENCY &&
        *frequency <= MAX_FREQUENCY;
}

void computeFftSpectrum()
{
    for (int i = 0; i < FFT_SAMPLES; i++)
        vImag[i] = 0.0f;

    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
}

double spectrumMagnitudeNear(double frequency)
{
    const double binWidth = (double)SAMPLING_FREQUENCY / FFT_SAMPLES;
    const int centerBin = (int)round(frequency / binWidth);
    const int minBin = max(1, centerBin - 2);
    const int maxBin = min(FFT_SAMPLES / 2 - 1, centerBin + 2);
    float peak = 0.0f;

    for (int bin = minBin; bin <= maxBin; bin++)
        peak = max(peak, vReal[bin]);

    return peak;
}

// ============================================================
// FFT FALLBACK WITH PARABOLIC PEAK INTERPOLATION
// ============================================================
bool estimateFftFrequency(double* frequency)
{
    computeFftSpectrum();

    const double binWidth = (double)SAMPLING_FREQUENCY / FFT_SAMPLES;
    const int minBin = max(1, (int)(MIN_FREQUENCY / binWidth));
    const int maxBin = min(FFT_SAMPLES / 2 - 1, (int)(MAX_FREQUENCY / binWidth));

    if (minBin >= maxBin)
        return false;

    int peakIndex = minBin;
    float peakValue = vReal[minBin];
    for (int i = minBin + 1; i <= maxBin; i++)
    {
        if (vReal[i] > peakValue)
        {
            peakValue = vReal[i];
            peakIndex = i;
        }
    }

    if (peakIndex <= minBin || peakIndex >= maxBin || peakValue <= 0.0f)
        return false;

    const double y1 = log((double)vReal[peakIndex - 1] + 1e-9);
    const double y2 = log((double)vReal[peakIndex] + 1e-9);
    const double y3 = log((double)vReal[peakIndex + 1] + 1e-9);
    const double denominator = y1 - 2.0 * y2 + y3;
    double offset = 0.0;

    if (fabs(denominator) > 1e-12)
    {
        offset = 0.5 * (y1 - y3) / denominator;
        offset = constrain(offset, -0.5, 0.5);
    }

    *frequency = (peakIndex + offset) * binWidth;
    return isfinite(*frequency) &&
        *frequency >= MIN_FREQUENCY &&
        *frequency <= MAX_FREQUENCY;
}

// ============================================================
// READ I2S (runs only in the audio task)
// ============================================================
bool readAudioSamples()
{
    const size_t samplesPerRead = 256;
    size_t samplesRead = 0;

    while (samplesRead < FFT_SAMPLES)
    {
        size_t bytesRead = 0;
        size_t samplesToRead =
            min(samplesPerRead, (size_t)FFT_SAMPLES - samplesRead);

        esp_err_t result = i2s_read(
            I2S_PORT,
            &i2sBuffer[samplesRead],
            samplesToRead * sizeof(i2sBuffer[0]),
            &bytesRead,
            portMAX_DELAY
        );

        if (result != ESP_OK || bytesRead == 0 ||
            bytesRead % sizeof(i2sBuffer[0]) != 0)
        {
            return false;
        }

        samplesRead += bytesRead / sizeof(i2sBuffer[0]);
    }

    return true;
}

// ============================================================
// PROCESS AUDIO
// ============================================================
bool processAudio()
{
    if (!readAudioSamples())
        return false;

    float mean = 0.0f;
    for (int i = 0; i < FFT_SAMPLES; i++)
    {
        mean += (float)(i2sBuffer[i] >> 14);
    }
    mean /= FFT_SAMPLES;

    float maxAmplitude = 0.0f;
    float sumSquares = 0.0f;
    for (int i = 0; i < FFT_SAMPLES; i++)
    {
        const float sample = (float)(i2sBuffer[i] >> 14) - mean;
        const float absoluteSample = fabsf(sample);
        if (absoluteSample > maxAmplitude)
            maxAmplitude = absoluteSample;
        sumSquares += sample * sample;

        vReal[i] = sample;
        vImag[i] = 0.0f;
    }

    signalPeak = maxAmplitude;
    signalRms = sqrtf(sumSquares / FFT_SAMPLES);
    if (signalPeak < MIN_SIGNAL_PEAK_AMPLITUDE ||
        signalRms < MIN_SIGNAL_RMS_AMPLITUDE)
        return false;

    double rawFrequency = 0.0;
    const bool yinValid = estimateAutocorrelationFrequency(&rawFrequency);
    if (!yinValid)
    {
        if (!estimateFftFrequency(&rawFrequency))
            return false;
    }
    else
    {
        computeFftSpectrum();

        const double subharmonicFrequency = rawFrequency / 2.0;
        const int subharmonicLag = (int)round(
            SAMPLING_FREQUENCY / subharmonicFrequency
        );

        if (subharmonicFrequency >= MIN_FREQUENCY &&
            subharmonicLag <= FFT_SAMPLES / 2 &&
            yinDifference[subharmonicLag] <= 0.30f)
        {
            const double fundamentalMagnitude =
                spectrumMagnitudeNear(subharmonicFrequency);
            const double octaveMagnitude =
                spectrumMagnitudeNear(rawFrequency);

            if (octaveMagnitude > 0.0 &&
                fundamentalMagnitude >= OCTAVE_FUNDAMENTAL_RATIO * octaveMagnitude)
            {
                rawFrequency = subharmonicFrequency;
            }
        }
    }

    int candidateNoteIndex = findNearestNote(rawFrequency);
    if (stableNoteIndex < 0)
    {
        stableNoteIndex = candidateNoteIndex;
        smoothFreq = rawFrequency;
        noteStableCount = NOTE_STABILITY_FRAMES;
    }
    else if (candidateNoteIndex != stableNoteIndex)
    {
        if (candidateNoteIndex == pendingNoteIndex)
        {
            if (noteStableCount < NOTE_STABILITY_FRAMES)
                noteStableCount++;
        }
        else
        {
            pendingNoteIndex = candidateNoteIndex;
            noteStableCount = 1;
        }

        if (noteStableCount >= NOTE_STABILITY_FRAMES)
        {
            stableNoteIndex = candidateNoteIndex;
            pendingNoteIndex = -1;
            noteStableCount = 0;
            smoothFreq = rawFrequency;
        }
    }
    else
    {
        pendingNoteIndex = -1;
        noteStableCount = 0;
        smoothFreq += FREQUENCY_SMOOTHING * (rawFrequency - smoothFreq);
    }

    if (stableNoteIndex < 0)
        return false;

    detectedFrequency = smoothFreq;
    targetFrequency = notes[stableNoteIndex].frequency;
    detectedNote = notes[stableNoteIndex].name;
    cents = 1200.0 * log2(detectedFrequency / targetFrequency);

    if (cents < -5.0)
        tunerStatus = "LOW";
    else if (cents > 5.0)
        tunerStatus = "HIGH";
    else
        tunerStatus = "IN TUNE";

    signalDetected = true;
    publishTelemetry();
    return true;
}

// ============================================================
// ROOT PAGE
// ============================================================
void handleRoot()
{
    server.send_P(
        200,
        "text/html",
        MAIN_PAGE
    );
}

// ============================================================
// JSON API
// ============================================================
void handleData()
{
    TunerTelemetry telemetry;
    portENTER_CRITICAL(&telemetryMux);
    telemetry = latestTelemetry;
    portEXIT_CRITICAL(&telemetryMux);

    String json = "{";
    json.reserve(200);

    json += "\"signal\":";
    json += telemetry.signal ? "true" : "false";
    json += ",";

    json += "\"note\":\"";
    json += telemetry.note;
    json += "\",";

    json += "\"frequency\":";
    json += String(telemetry.frequency, 2);
    json += ",";

    json += "\"target\":";
    json += String(telemetry.target, 2);
    json += ",";

    json += "\"cents\":";
    json += String(telemetry.cents, 2);
    json += ",";

    json += "\"status\":\"";
    json += telemetry.status;
    json += "\",";

    json += "\"level\":";
    json += String(telemetry.peak, 2);
    json += ",";

    json += "\"rms\":";
    json += String(telemetry.rms, 2);

    json += "}";

    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(
        200,
        "application/json",
        json
    );
}

void audioTask(void* parameter);

// ============================================================
// SETUP
// ============================================================
void setup()
{
    Serial.begin(115200);

    delay(1000);

    Serial.println();
    Serial.println("======================================");
    Serial.println(" ESP32 CHROMATIC GUITAR TUNER");
    Serial.println("======================================");

    // --------------------------------------------------------
    // I2S
    // --------------------------------------------------------
    Serial.println("[1] Khoi tao I2S...");

    i2sReady = setupI2S();
    if (i2sReady)
    {
        Serial.println("    I2S OK!");
    }
    else
    {
        Serial.println("    I2S initialization failed; audio processing disabled.");
    }

    Serial.print("    SCK = GPIO ");
    Serial.println(I2S_SCK);

    Serial.print("    WS  = GPIO ");
    Serial.println(I2S_WS);

    Serial.print("    SD  = GPIO ");
    Serial.println(I2S_SD);

    // --------------------------------------------------------
    // WIFI
    // --------------------------------------------------------
    Serial.println();
    Serial.println("[2] Ket noi WiFi...");

    WiFi.mode(WIFI_AP_STA);
    WiFi.setSleep(false);
    WiFi.begin(ssid, password);

    int retry = 0;
    while (WiFi.status() != WL_CONNECTED && retry < 40)
    {
        delay(500);
        Serial.print(".");
        retry++;
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.println("    WiFi ket noi THANH CONG!");
        Serial.print("    SSID: ");
        Serial.println(ssid);
        Serial.print("    IP: ");
        Serial.println(WiFi.localIP());
    }
    else
    {
        Serial.println("    WiFi ket noi THAT BAI! Dung AP du phong.");
    }

    WiFi.softAP("ESP32_TUNER", "12345678");
    Serial.print("    AP: ESP32_TUNER  http://");
    Serial.println(WiFi.softAPIP());

    // --------------------------------------------------------
    // WEB SERVER
    // --------------------------------------------------------
    Serial.println();
    Serial.println("[3] Khoi tao Web Server...");

    server.on("/", HTTP_GET, handleRoot);
    server.on("/api/data", HTTP_GET, handleData);
    server.begin();

    Serial.println("    Web Server OK!");
    Serial.println();
    Serial.println("======================================");

    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.print(" Mo trinh duyet: http://");
        Serial.print(WiFi.localIP());
        Serial.println("/");
    }
    else
    {
        Serial.print(" Mo trinh duyet: http://");
        Serial.print(WiFi.softAPIP());
        Serial.println("/");
    }

    Serial.println(" Cho tin hieu guitar...");
    Serial.println("======================================");

    if (i2sReady)
    {
        const BaseType_t taskResult = xTaskCreatePinnedToCore(
            audioTask,
            "audio",
            8192,
            nullptr,
            1,
            nullptr,
            0
        );

        if (taskResult != pdPASS)
            Serial.println("    Audio task creation failed; audio processing disabled.");
    }
}

// ============================================================
// AUDIO TASK
// ============================================================
void audioTask(void* parameter)
{
    (void)parameter;
    static uint32_t lastOk = 0;

    for (;;)
    {
        if (processAudio())
        {
            lastOk = millis();
        }
        else if (millis() - lastOk > HOLD_MS)
        {
            clearResult();
        }

        vTaskDelay(1);
    }
}

// ============================================================
// LOOP (web server only)
// ============================================================
void loop()
{
    server.handleClient();
    delay(2);
}
