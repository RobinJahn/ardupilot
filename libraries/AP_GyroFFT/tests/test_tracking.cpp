#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_GyroFFT/AP_GyroFFT.h>
#include <AP_Arming/AP_Arming.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if HAL_GYROFFT_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL

// AP_GyroFFT asks whether the vehicle is armed
class Arming : public AP_Arming {
public:
    Arming() : AP_Arming() {}
    bool arm(AP_Arming::Method method, bool do_arming_checks=true) override { return false; }
};
static Arming arming;

// a failing self-test sends a message
static GCS_Dummy _gcs;

#define SAMPLE_RATE_HZ 4000
#define WINDOW_SIZE 256
#define MIN_HZ 110
#define MAX_HZ 420
#define OPTION_POST_FILTER 1U
#define OPTION_FIXED_PEAKS 4U
#define OPTION_NO_YAW 8U
#define ROLL 0
#define PITCH 1
#define YAW 2
#define NUM_PEAKS AP_HAL::DSP::MAX_TRACKED_PEAKS

/*
  Runs the peak tracking of AP_GyroFFT on a gyro signal that is made of sine waves, frame by frame and
  without the inertial sensor and the FFT thread. The name makes this class a friend of AP_GyroFFT
 */
class ReplayGyroFFT {
public:
    struct Line {
        float freq_hz;
        float amplitude_dps;
        float phase;
    };

    ReplayGyroFFT(uint32_t options, uint16_t window_size = WINDOW_SIZE, uint16_t min_hz = MIN_HZ, uint16_t sample_rate_hz = SAMPLE_RATE_HZ)
    {
        AP_GyroFFT::_singleton = nullptr;
        fft = NEW_NOTHROW AP_GyroFFT();
        fft->_enable.set(1);
        fft->_window_size.set(window_size);
        fft->_window_overlap.set(0.75f);
        fft->_fft_min_hz.set(min_hz);
        fft->_fft_max_hz.set(MAX_HZ);
        fft->_snr_threshold_db.set(10);
        fft->_options.set(options);

        // as AP_GyroFFT::init()
        fft->_samples_per_frame = (1.0f - fft->_window_overlap) * fft->_window_size;
        fft->_fft_sampling_rate_hz = sample_rate_hz;
        fft->_ref_energy = NEW_NOTHROW Vector3f[window_size];
        fft->_tracked_peaks = NUM_PEAKS;
        fft->_harmonic_multiplier = 2.0f;
        fft->_state = hal.dsp->fft_init(window_size, sample_rate_hz, 0);
        // an axis is not healthy when its last frame is older than five frame times. The frames of this
        // test are not run in real time
        fft->_frame_time_ms = 60000;
        const float output_rate = float(sample_rate_hz) / fft->_samples_per_frame;
        for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            fft->_thread_state._center_freq_hz[axis] = min_hz;
            for (uint8_t peak = 0; peak < NUM_PEAKS; peak++) {
                fft->_thread_state._center_freq_hz_filtered[peak][axis] = min_hz;
            }
            fft->_harmonic_fit_filter[axis].set_cutoff_frequency(output_rate, MIN(output_rate * 0.48f, 15.0f));
        }
        const float scale_factor = fft->using_post_filter_samples() ? 0.1f : 1.0f;
        for (uint8_t peak = 0; peak < NUM_PEAKS; peak++) {
            fft->_center_freq_filter[peak].set_cutoff_frequency(output_rate, output_rate * 0.48f * scale_factor);
            fft->_center_freq_energy_filter[peak].set_cutoff_frequency(output_rate, output_rate * 0.25f * scale_factor);
            fft->_center_bandwidth_filter[peak].set_cutoff_frequency(output_rate, output_rate * 0.25f * scale_factor);
        }
        fft->_output_rate_hz = output_rate;
        fft->_freq_filter_cutoff_hz = fft->_freq_filter_default_hz = output_rate * 0.48f * scale_factor;
        if (options & OPTION_NO_YAW) {
            fft->_num_axes = 2;
        }
        // the noise reference stays at zero, which it nearly is on a vehicle at rest
        fft->_thread_state._noise_needs_calibration = 0;
        fft->_initialized = true;
        fft->_thread_created = true;
        fft->_analysis_enabled = true;
        fft->_calibrated = true;
        fft->update_parameters(true);

        for (uint8_t axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            samples[axis].set_size(window_size + fft->_samples_per_frame);
            // the window is complete with the samples of one more frame
            for (uint16_t i = 0; i < window_size - fft->_samples_per_frame; i++) {
                samples[axis].push(next_sample(axis));
            }
        }
    }

    ~ReplayGyroFFT()
    {
        delete[] fft->_ref_energy;
        delete fft->_state;
        delete fft;
        AP_GyroFFT::_singleton = nullptr;
    }

    CLASS_NO_COPY(ReplayGyroFFT);

    // a sine wave on the gyro of one axis, an amplitude of zero removes it
    void set_line(uint8_t axis, uint8_t line, float freq_hz, float amplitude_dps)
    {
        lines[axis][line].freq_hz = freq_hz;
        lines[axis][line].amplitude_dps = amplitude_dps;
    }

    // a body rate on one axis that changes direction every half period, as with stick inputs. It is a
    // square wave through a number of low-pass filters, the more of them the smoother the change.
    // An amplitude of zero removes it
    void set_rate_steps(uint8_t axis, float amplitude_dps, float period_s, float filter_hz = 30, uint8_t num_filters = 1)
    {
        step_amplitude_dps[axis] = amplitude_dps;
        step_period_samples[axis] = period_s * fft->_fft_sampling_rate_hz;
        step_filter_hz[axis] = filter_hz;
        step_num_filters[axis] = MIN(num_filters, MAX_STEP_FILTERS);
    }

    // the cutoff of the filter on the frequency of fixed peaks, as the parameter when it is changed
    void set_peak_filter(float cutoff_hz)
    {
        fft->_peak_filter_hz.set(cutoff_hz);
        fft->update_parameters(true);
    }

    // the cutoff that the filters on the peak frequencies are set to
    float peak_filter_hz() const
    {
        return fft->_freq_filter_cutoff_hz;
    }

    // white noise on all axes
    void set_noise(float rms_dps)
    {
        noise_dps = rms_dps * sqrtf(3);
    }

    // run FFT frames on all axes that are analysed, as AP_GyroFFT::run_cycle() and AP_GyroFFT::update()
    void run(uint16_t frames = 1)
    {
        for (uint16_t frame = 0; frame < frames; frame++) {
            for (uint8_t axis = 0; axis < fft->_num_axes; axis++) {
                for (uint16_t i = 0; i < fft->_samples_per_frame; i++) {
                    samples[axis].push(next_sample(axis));
                }
                fft->_update_axis = axis;
                hal.dsp->fft_start(fft->_state, samples[axis], fft->_samples_per_frame);
                const uint16_t bin_max = hal.dsp->fft_analyse(fft->_state, fft->_config._fft_start_bin, fft->_config._fft_end_bin, fft->_config._attenuation_cutoff);
                fft->update_ref_energy(bin_max);
                fft->calculate_noise(false, fft->_config);
            }
            fft->update();
        }
    }

    // the frequency that a tracked peak holds
    float peak_freq_hz(uint8_t axis, uint8_t peak) const
    {
        return fft->_thread_state._center_freq_hz_filtered[peak][axis];
    }

    // the frequencies that a notch filter of this axis is given
    // the frequencies that the notches of an axis are set to, without the notches that are off
    uint8_t notch_freqs_hz(uint8_t axis, float freqs[NUM_PEAKS]) const
    {
        float stages[NUM_PEAKS];
        const uint8_t num_stages = stage_freqs_hz(axis, stages);
        uint8_t count = 0;
        for (uint8_t i = 0; i < num_stages; i++) {
            if (is_positive(stages[i])) {
                freqs[count++] = stages[i];
            }
        }
        return count;
    }

    // the list of frequencies for the notches of an axis as the notch filter gets it: one place for each
    // notch, zero for a notch that is off
    uint8_t stage_freqs_hz(uint8_t axis, float freqs[NUM_PEAKS]) const
    {
        return fft->get_axis_noise_center_frequencies_hz(axis, NUM_PEAKS, freqs);
    }

    uint8_t health(uint8_t axis) const
    {
        return fft->_health[axis];
    }

    float bin_resolution_hz() const
    {
        return fft->_state->_bin_resolution;
    }

    // whether a notch of this axis is within 12Hz of the frequency, a notch for a peak of this FFT is wider
    bool has_notch_at(uint8_t axis, float freq_hz) const
    {
        float freqs[NUM_PEAKS];
        const uint8_t num_freqs = notch_freqs_hz(axis, freqs);
        for (uint8_t i = 0; i < num_freqs; i++) {
            if (fabsf(freqs[i] - freq_hz) < 12) {
                return true;
            }
        }
        return false;
    }

    // largest distance of a notch frequency of this axis to the nearest of the two given frequencies
    float notch_distance_hz(uint8_t axis, float freq1_hz, float freq2_hz) const
    {
        float freqs[NUM_PEAKS];
        const uint8_t num_freqs = notch_freqs_hz(axis, freqs);
        float distance = 0;
        for (uint8_t i = 0; i < num_freqs; i++) {
            distance = MAX(distance, MIN(fabsf(freqs[i] - freq1_hz), fabsf(freqs[i] - freq2_hz)));
        }
        return distance;
    }

    // set which peaks are tracked and at which frequencies, in place of running frames
    void set_peaks(uint8_t axis, uint8_t healthy_peaks, float freq0_hz, float freq1_hz, float freq2_hz, float energy)
    {
        const float freqs[NUM_PEAKS] { freq0_hz, freq1_hz, freq2_hz };
        for (uint8_t peak = 0; peak < NUM_PEAKS; peak++) {
            fft->_thread_state._center_freq_hz_filtered[peak][axis] = freqs[peak];
            fft->_thread_state._center_freq_energy_filtered[peak][axis] = energy;
        }
        fft->_thread_state._healthy_peaks[axis] = healthy_peaks;
        fft->_thread_state._health[axis] = __builtin_popcount(healthy_peaks);
        // all axes are up to date
        for (uint8_t i = 0; i < XYZ_AXIS_COUNT; i++) {
            fft->_thread_state._health_ms[i] = fft->_thread_state._health[i] != 0 ? AP_HAL::millis() : 0;
        }
        fft->update();
    }

    // make the last frame of an axis older than what an axis is healthy with
    void set_stale(uint8_t axis)
    {
        const uint32_t now_ms = AP_HAL::millis();
        for (uint8_t i = 0; i < XYZ_AXIS_COUNT; i++) {
            if (i == axis) {
                fft->_thread_state._health_ms[i] = now_ms - 10000;
            } else if (fft->_thread_state._health_ms[i] != 0) {
                fft->_thread_state._health_ms[i] = now_ms;
            }
        }
        const uint32_t frame_time_ms = fft->_frame_time_ms;
        fft->_frame_time_ms = fft->_samples_per_frame * 1000 / fft->_fft_sampling_rate_hz;
        fft->update();
        fft->_frame_time_ms = frame_time_ms;
    }

    float self_test()
    {
        return fft->self_test_bin_frequencies();
    }

    AP_GyroFFT *fft;

private:
    float random()
    {
        seed = seed * 1664525U + 1013904223U;
        return (seed >> 8) * (1.0f / 16777216.0f);
    }

    float next_sample(uint8_t axis)
    {
        float sample = radians(noise_dps) * (random() * 2.0f - 1.0f);
        for (auto &line : lines[axis]) {
            sample += radians(line.amplitude_dps) * sinf(line.phase);
            line.phase = wrap_2PI(line.phase + 2.0f * M_PI * line.freq_hz / fft->_fft_sampling_rate_hz);
        }
        if (step_period_samples[axis] > 0) {
            float rate_dps = (sample_count[axis] % step_period_samples[axis]) * 2 < step_period_samples[axis] ? step_amplitude_dps[axis] : -step_amplitude_dps[axis];
            const float alpha = calc_lowpass_alpha_dt(1.0f / fft->_fft_sampling_rate_hz, step_filter_hz[axis]);
            for (uint8_t i = 0; i < step_num_filters[axis]; i++) {
                step_rate_dps[axis][i] += (rate_dps - step_rate_dps[axis][i]) * alpha;
                rate_dps = step_rate_dps[axis][i];
            }
            sample += radians(rate_dps);
        }
        sample_count[axis]++;
        // the scale of the gyro window of the inertial sensor
        return sample * (INT16_MAX / radians(2000));
    }

    FloatBuffer samples[XYZ_AXIS_COUNT];
    Line lines[XYZ_AXIS_COUNT][3] {};
    float step_amplitude_dps[XYZ_AXIS_COUNT] {};
    uint32_t step_period_samples[XYZ_AXIS_COUNT] {};
    static const uint8_t MAX_STEP_FILTERS = 3;
    float step_rate_dps[XYZ_AXIS_COUNT][MAX_STEP_FILTERS] {};
    float step_filter_hz[XYZ_AXIS_COUNT] {};
    uint8_t step_num_filters[XYZ_AXIS_COUNT] {};
    uint32_t sample_count[XYZ_AXIS_COUNT] {};
    // noise that is well below what is detected as a signal
    float noise_dps = 0.02f;
    uint32_t seed = 12345;
};

// frames after which a signal that started or stopped fills the window, and a peak without a signal is lost
#define SETTLE_FRAMES 12

/*
  without the option a peak that has lost its signal moves to the minimum frequency, with the option
  it keeps its frequency. In both cases the notch does not get it
 */
TEST(GyroFFTTracking, LostPeakKeepsFrequency)
{
    for (const bool fixed_peaks : {false, true}) {
        ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
        float freqs[NUM_PEAKS];

        replay.set_line(ROLL, 0, 250, 2);
        replay.run(40);
        EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 1);
        EXPECT_NEAR(freqs[0], 250, 1);
        EXPECT_EQ(replay.notch_freqs_hz(PITCH, freqs), 0);

        replay.set_line(ROLL, 0, 250, 0);
        replay.run(60);
        EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 0);
        if (fixed_peaks) {
            EXPECT_NEAR(replay.peak_freq_hz(ROLL, 0), 250, 1);
        } else {
            EXPECT_NEAR(replay.peak_freq_hz(ROLL, 0), MIN_HZ, 1);
        }
    }
}

/*
  a signal that returns, at the same or at another frequency. With the option the notch is on it in
  every frame in which it has a frequency. Without the option the peak comes up from the minimum frequency
 */
TEST(GyroFFTTracking, ReturningSignal)
{
    for (const float return_freq_hz : {250.0f, 330.0f}) {
        for (const bool fixed_peaks : {false, true}) {
            ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
            float freqs[NUM_PEAKS];

            replay.set_line(ROLL, 0, 250, 2);
            replay.run(40);
            replay.set_line(ROLL, 0, 250, 0);
            replay.run(60);
            ASSERT_EQ(replay.notch_freqs_hz(ROLL, freqs), 0);

            replay.set_line(ROLL, 0, return_freq_hz, 2);
            float max_distance_hz = 0;
            uint16_t frames_to_notch = 0;
            for (uint16_t frame = 1; frame <= 40; frame++) {
                replay.run();
                if (replay.notch_freqs_hz(ROLL, freqs) > 0 && frames_to_notch == 0) {
                    frames_to_notch = frame;
                }
                max_distance_hz = MAX(max_distance_hz, replay.notch_distance_hz(ROLL, return_freq_hz, return_freq_hz));
            }
            // the signal is detected in the first frames
            EXPECT_GT(frames_to_notch, 0);
            EXPECT_LE(frames_to_notch, 3);
            EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 1);
            EXPECT_NEAR(freqs[0], return_freq_hz, 1);
            if (fixed_peaks) {
                EXPECT_LT(max_distance_hz, replay.bin_resolution_hz());
            } else {
                EXPECT_GT(max_distance_hz, replay.bin_resolution_hz() * 4);
            }
        }
    }
}

/*
  a signal that is replaced by one at another frequency. With the option a peak without a signal starts
  at the new one, so that a notch is on it as soon as it is detected and there is no frame without a
  notch on one of the two. Without the option the peak moves through the frequencies in between
 */
TEST(GyroFFTTracking, ReplacedSignal)
{
    for (const bool fixed_peaks : {false, true}) {
        ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
        float freqs[NUM_PEAKS];

        replay.set_line(PITCH, 0, 180, 2);
        replay.run(40);
        ASSERT_EQ(replay.notch_freqs_hz(PITCH, freqs), 1);
        ASSERT_NEAR(freqs[0], 180, 1);

        replay.set_line(PITCH, 0, 300, 2);
        uint16_t frames_to_notch = 0;
        uint16_t frames_on_neither = 0;
        for (uint16_t frame = 1; frame <= 40; frame++) {
            replay.run();
            EXPECT_GT(replay.notch_freqs_hz(PITCH, freqs), 0);
            if (replay.has_notch_at(PITCH, 300)) {
                if (frames_to_notch == 0) {
                    frames_to_notch = frame;
                }
            } else if (!replay.has_notch_at(PITCH, 180)) {
                frames_on_neither++;
            }
        }
        EXPECT_EQ(replay.notch_freqs_hz(PITCH, freqs), 1);
        EXPECT_NEAR(freqs[0], 300, 1);
        if (fixed_peaks) {
            EXPECT_LE(frames_to_notch, 3);
            EXPECT_EQ(frames_on_neither, 0);
        } else {
            EXPECT_GE(frames_to_notch, 8);
            EXPECT_GE(frames_on_neither, 4);
        }
    }
}

/*
  two signals that take turns on one axis, each for longer than a peak is kept without one. With the
  option the notch is on the one that is there, from the first frame it is detected in
 */
TEST(GyroFFTTracking, AlternatingSignals)
{
    ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS);
    float freqs[NUM_PEAKS];
    const float line_hz[2] { 200, 330 };
    float max_distance_hz = 0;

    replay.run(SETTLE_FRAMES);
    for (uint8_t turn = 0; turn < 10; turn++) {
        const float freq_hz = line_hz[turn % 2];
        replay.set_line(ROLL, 0, freq_hz, 2);
        for (uint16_t frame = 0; frame < 30; frame++) {
            replay.run();
            max_distance_hz = MAX(max_distance_hz, replay.notch_distance_hz(ROLL, freq_hz, freq_hz));
            if (frame >= 3) {
                EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 1);
            }
        }
        replay.set_line(ROLL, 0, freq_hz, 0);
        replay.run(SETTLE_FRAMES);
        EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 0);
    }
    EXPECT_LT(max_distance_hz, replay.bin_resolution_hz());
}

/*
  two signals on one axis of which only one is above the detection threshold at a time, as seen in flight
  at zero throttle: a steady one that dips below it while the other comes in bursts. Each keeps its own
  tracked peak and its own notch. A tracked peak that has a signal is not given the other signal, which
  would move it back and forth between the two
 */
TEST(GyroFFTTracking, SignalsTakingTurns)
{
    ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS);
    float freqs[NUM_PEAKS];
    const float steady_hz = 175;
    const float burst_hz = 410;

    // the burst first, so that the steady signal does not have the first tracked peak
    replay.set_line(PITCH, 1, burst_hz, 2);
    replay.run(40);
    replay.set_line(PITCH, 1, burst_hz, 0);
    replay.set_line(PITCH, 0, steady_hz, 1);
    replay.run(40);
    ASSERT_TRUE(replay.has_notch_at(PITCH, steady_hz));
    ASSERT_FALSE(replay.has_notch_at(PITCH, burst_hz));

    // which notch the steady signal has
    float stages[NUM_PEAKS];
    replay.stage_freqs_hz(PITCH, stages);
    uint8_t steady_stage = 0;
    while (steady_stage < NUM_PEAKS - 1 && fabsf(stages[steady_stage] - steady_hz) > 12) {
        steady_stage++;
    }
    ASSERT_GT(steady_stage, 0);
    uint16_t frames_on_other_stage = 0;

    uint16_t frames_between = 0;
    uint16_t burst_frames_without_notch = 0;
    uint16_t steady_frames_without_notch = 0;
    uint16_t frames_with_both = 0;
    for (uint8_t cycle = 0; cycle < 8; cycle++) {
        for (const bool burst : {true, false}) {
            replay.set_line(PITCH, 0, steady_hz, burst ? 0.1f : 1);
            replay.set_line(PITCH, 1, burst_hz, burst ? 2 : 0);
            for (uint8_t frame = 0; frame < 12; frame++) {
                replay.run();
                const uint8_t count = replay.notch_freqs_hz(PITCH, freqs);
                for (uint8_t i = 0; i < count; i++) {
                    if (freqs[i] > steady_hz + 2 * replay.bin_resolution_hz() && freqs[i] < burst_hz - 2 * replay.bin_resolution_hz()) {
                        frames_between++;
                    }
                }
                // a signal fills the window after four frames
                if (frame >= 4 && !replay.has_notch_at(PITCH, burst ? burst_hz : steady_hz)) {
                    (burst ? burst_frames_without_notch : steady_frames_without_notch)++;
                }
                if (replay.has_notch_at(PITCH, burst_hz) && replay.has_notch_at(PITCH, steady_hz)) {
                    frames_with_both++;
                }
                // the notch of the steady signal is the same one whether the burst has a notch or not,
                // it does not have to move there from the frequency of the burst
                const uint8_t num_stages = replay.stage_freqs_hz(PITCH, stages);
                if (replay.has_notch_at(PITCH, steady_hz) && (steady_stage >= num_stages || fabsf(stages[steady_stage] - steady_hz) > 12)) {
                    frames_on_other_stage++;
                }
            }
        }
    }
    EXPECT_EQ(frames_between, 0);
    EXPECT_EQ(frames_on_other_stage, 0);
    EXPECT_EQ(burst_frames_without_notch, 0);
    EXPECT_EQ(steady_frames_without_notch, 0);
    // the notch of the signal that has gone stays for the frames its tracked peak is carried
    EXPECT_GE(frames_with_both, 8 * 2 * 4);
}

/*
  a signal that is wider than a bin has its highest point up to two bins away in the next frame. The
  peak that has it follows. A second peak beside it would be a second notch on the same signal
 */
TEST(GyroFFTTracking, SignalThatSteps)
{
    ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS);
    const float freqs_hz[2] { 180, 212 };
    const uint8_t hold_frames = 8;

    replay.set_line(PITCH, 0, freqs_hz[0], 1.5f);
    replay.run(SETTLE_FRAMES);

    float notches[NUM_PEAKS];
    for (uint8_t step = 1; step <= 12; step++) {
        replay.set_line(PITCH, 0, freqs_hz[step % 2], 1.5f);
        for (uint8_t frame = 0; frame < hold_frames; frame++) {
            replay.run();
            EXPECT_EQ(replay.notch_freqs_hz(PITCH, notches), 1U);
        }
        // it is at the signal by the time of the next step
        EXPECT_TRUE(replay.has_notch_at(PITCH, freqs_hz[step % 2]));
    }
}

/*
  a signal that moves slowly is still smoothed with the option: the peak follows it without a jump
  and lags it
 */
TEST(GyroFFTTracking, DriftingSignalIsSmoothed)
{
    ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS);
    float freqs[NUM_PEAKS];

    float freq_hz = 250;
    replay.set_line(ROLL, 0, freq_hz, 2);
    replay.run(40);
    float last_hz = replay.peak_freq_hz(ROLL, 0);
    ASSERT_NEAR(last_hz, freq_hz, 1);

    float max_step_hz = 0;
    for (uint16_t frame = 0; frame < 200; frame++) {
        // 31 Hz per second, as fast as a resonance moves with the throttle
        freq_hz += 0.5f;
        replay.set_line(ROLL, 0, freq_hz, 2);
        replay.run();
        ASSERT_EQ(replay.notch_freqs_hz(ROLL, freqs), 1);
        max_step_hz = MAX(max_step_hz, fabsf(freqs[0] - last_hz));
        last_hz = freqs[0];
    }
    EXPECT_LT(max_step_hz, 2);
    // behind the signal by the delay of the smoothing
    EXPECT_GT(freq_hz - last_hz, 1);
    EXPECT_LT(freq_hz - last_hz, 6);
}

/*
  a steady signal while the body rate changes direction, as with stick inputs. In the frames of such a
  change the largest peaks can be elsewhere. The median and the low pass on the frequency of a peak that
  has a signal keep the notch on it. With changes that are much sharper than those of an airframe the
  peak is moved away for a few frames now and then
 */
TEST(GyroFFTTracking, SteadySignalDuringRateSteps)
{
    const struct {
        float freq_hz;
        float step_dps;
    } cases[] = { {250, 150}, {235, 150}, {350, 400}, {150, 400} };

    for (const bool sharp : {false, true}) {
        for (const auto &test : cases) {
            ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS);
            replay.set_line(PITCH, 0, test.freq_hz, 1);
            replay.run(40);
            // a change of direction every quarter of a second
            if (sharp) {
                replay.set_rate_steps(PITCH, test.step_dps, 0.5f, 30, 1);
            } else {
                replay.set_rate_steps(PITCH, test.step_dps, 0.5f, 25, 2);
            }
            uint16_t frames_with_notch = 0;
            float max_distance_hz = 0;
            for (uint16_t frame = 0; frame < 1000; frame++) {
                replay.run();
                if (replay.has_notch_at(PITCH, test.freq_hz)) {
                    frames_with_notch++;
                }
                max_distance_hz = MAX(max_distance_hz, fabsf(replay.peak_freq_hz(PITCH, 0) - test.freq_hz));
            }
            EXPECT_GE(frames_with_notch, sharp ? 900 : 990) << test.freq_hz << "Hz, steps of " << test.step_dps << "deg/s";
            EXPECT_LT(max_distance_hz, replay.bin_resolution_hz() * (sharp ? 2 : 1)) << test.freq_hz << "Hz, steps of " << test.step_dps << "deg/s";
        }
    }
}

/*
  three signals on one axis whose order by size changes. The peaks stay with the signals they are near
  to, but now and then they are given the signals in the order of their size. Smoothed less, a peak is
  back at its signal sooner, so each signal has its notch in more of the frames with the option
 */
TEST(GyroFFTTracking, SeveralSignals)
{
    const float line_hz[3] { 180, 260, 340 };
    uint16_t frames_with_notch[2][3] {};

    for (const bool fixed_peaks : {false, true}) {
        ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
        float freqs[NUM_PEAKS];
        float amplitude_dps[3] { 2, 1.5f, 1 };
        uint16_t frames_with_three = 0;

        for (uint16_t frame = 0; frame < 1020; frame++) {
            if (frame % 50 == 0) {
                const float first_dps = amplitude_dps[0];
                amplitude_dps[0] = amplitude_dps[1];
                amplitude_dps[1] = amplitude_dps[2];
                amplitude_dps[2] = first_dps;
                for (uint8_t i = 0; i < 3; i++) {
                    replay.set_line(ROLL, i, line_hz[i], amplitude_dps[i]);
                }
            }
            replay.run();
            if (frame < 20) {
                continue;
            }
            for (uint8_t i = 0; i < 3; i++) {
                if (replay.has_notch_at(ROLL, line_hz[i])) {
                    frames_with_notch[fixed_peaks][i]++;
                }
            }
            if (replay.notch_freqs_hz(ROLL, freqs) == NUM_PEAKS) {
                frames_with_three++;
            }
        }
        EXPECT_GE(frames_with_three, 990);
    }
    for (uint8_t i = 0; i < 3; i++) {
        EXPECT_GE(frames_with_notch[true][i], 930) << line_hz[i] << "Hz";
        EXPECT_GT(frames_with_notch[true][i], frames_with_notch[false][i]) << line_hz[i] << "Hz";
    }
}

/*
  a signal just above what is detected, in noise that gives peaks of its own now and then. The notch
  stays on the signal
 */
TEST(GyroFFTTracking, WeakSignalInNoise)
{
    ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS);
    replay.set_noise(1.0f);
    replay.set_line(PITCH, 0, 250, 0.4f);
    replay.run(40);
    uint16_t frames_with_notch = 0;
    for (uint16_t frame = 0; frame < 2000; frame++) {
        replay.run();
        if (replay.has_notch_at(PITCH, 250)) {
            frames_with_notch++;
        }
    }
    EXPECT_GE(frames_with_notch, 1900);
}

/*
  the peaks start at the minimum frequency and are healthy for the first frames in which nothing
  is found, as after any signal. With the option a peak starts at its first signal
 */
TEST(GyroFFTTracking, StartUp)
{
    for (const bool fixed_peaks : {false, true}) {
        ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
        float freqs[NUM_PEAKS];

        replay.run();
        EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), NUM_PEAKS);
        EXPECT_FLOAT_EQ(freqs[0], MIN_HZ);
        replay.run(FFT_MAX_MISSED_UPDATES);
        EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 0);
        if (fixed_peaks) {
            EXPECT_FLOAT_EQ(replay.peak_freq_hz(ROLL, 0), MIN_HZ);
        }

        replay.set_line(ROLL, 0, 300, 2);
        uint8_t num_freqs = 0;
        for (uint8_t frame = 0; frame < 4 && num_freqs == 0; frame++) {
            replay.run();
            num_freqs = replay.notch_freqs_hz(ROLL, freqs);
        }
        ASSERT_EQ(num_freqs, 1);
        if (fixed_peaks) {
            EXPECT_NEAR(freqs[0], 300, replay.bin_resolution_hz());
        } else {
            EXPECT_LT(freqs[0], 300 - replay.bin_resolution_hz() * 4);
        }
    }
}

/*
  a peak that stays without a signal stays lost. The count of the frames without one used to wrap
  after 256 frames, and the peak was healthy again for five frames
 */
TEST(GyroFFTTracking, LostPeakStaysLost)
{
    for (const bool fixed_peaks : {false, true}) {
        ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
        float freqs[NUM_PEAKS];

        replay.set_line(ROLL, 0, 250, 2);
        replay.run(40);
        replay.set_line(ROLL, 0, 250, 0);
        replay.run(SETTLE_FRAMES);
        for (uint16_t frame = 0; frame < 800; frame++) {
            replay.run();
            ASSERT_EQ(replay.health(ROLL), 0) << "frame " << frame;
            ASSERT_EQ(replay.notch_freqs_hz(ROLL, freqs), 0) << "frame " << frame;
        }
    }
}

/*
  signals below and above the range of the FFT. Without the option they are tracked as peaks at the
  minimum and at the maximum frequency. With it only the signal in the range is tracked
 */
TEST(GyroFFTTracking, SignalOutsideRange)
{
    for (const float outside_freq_hz : {100.0f, 450.0f}) {
        for (const bool fixed_peaks : {false, true}) {
            ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
            float freqs[NUM_PEAKS];

            replay.set_line(ROLL, 0, 250, 2);
            replay.set_line(ROLL, 1, outside_freq_hz, 3);
            replay.run(60);
            const uint8_t num_freqs = replay.notch_freqs_hz(ROLL, freqs);
            if (fixed_peaks) {
                EXPECT_EQ(num_freqs, 1);
                EXPECT_NEAR(freqs[0], 250, 1);
            } else {
                EXPECT_GT(num_freqs, 1);
                bool at_limit = false;
                for (uint8_t i = 0; i < num_freqs; i++) {
                    at_limit |= freqs[i] < MIN_HZ + replay.bin_resolution_hz() * 0.5f || freqs[i] > MAX_HZ - replay.bin_resolution_hz() * 0.5f;
                }
                EXPECT_TRUE(at_limit);
            }
        }
    }
}

/*
  the frequencies for the notches when the healthy peaks are not the first ones
 */
TEST(GyroFFTTracking, HealthyPeaksAreListed)
{
    float freqs[NUM_PEAKS];

    {
        // without the option the number of healthy peaks is taken from the first peak on
        ReplayGyroFFT replay(OPTION_POST_FILTER);
        replay.set_peaks(ROLL, 0b010, 150, 250, 350, 100);
        replay.set_peaks(PITCH, 0b101, 160, 260, 360, 100);
        EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 1);
        EXPECT_FLOAT_EQ(freqs[0], 150);
        EXPECT_EQ(replay.notch_freqs_hz(PITCH, freqs), 2);
        EXPECT_FLOAT_EQ(freqs[0], 160);
        EXPECT_FLOAT_EQ(freqs[1], 260);
    }

    ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS);
    replay.set_peaks(ROLL, 0b010, 150, 250, 350, 100);
    replay.set_peaks(PITCH, 0b101, 160, 260, 360, 300);
    EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 1);
    EXPECT_FLOAT_EQ(freqs[0], 250);
    EXPECT_EQ(replay.notch_freqs_hz(PITCH, freqs), 2);
    EXPECT_FLOAT_EQ(freqs[0], 160);
    EXPECT_FLOAT_EQ(freqs[1], 360);
    // yaw has the peaks of roll and pitch, each from the axis on which it is healthy
    EXPECT_EQ(replay.notch_freqs_hz(YAW, freqs), 3);
    EXPECT_FLOAT_EQ(freqs[0], 160);
    EXPECT_FLOAT_EQ(freqs[1], 250);
    EXPECT_FLOAT_EQ(freqs[2], 360);
    EXPECT_EQ(replay.fft->get_weighted_noise_center_frequencies_hz(2, freqs), 2);
    EXPECT_FLOAT_EQ(freqs[1], 250);
    // the single frequency is the first peak, which only pitch has
    EXPECT_FLOAT_EQ(replay.fft->get_weighted_noise_center_freq_hz(), 160);

    // a peak that is healthy on both axes is weighted with the energy
    replay.set_peaks(ROLL, 0b011, 150, 250, 350, 100);
    EXPECT_EQ(replay.notch_freqs_hz(YAW, freqs), 3);
    EXPECT_FLOAT_EQ(freqs[0], (150.0f * 100 + 160.0f * 300) / 400);
    EXPECT_FLOAT_EQ(freqs[1], 250);
    EXPECT_FLOAT_EQ(replay.fft->get_weighted_noise_center_freq_hz(), (150.0f * 100 + 160.0f * 300) / 400);

    // no healthy peak on an axis, and none at all. After the other filters there is nothing to filter then
    replay.set_peaks(ROLL, 0, 150, 250, 350, 100);
    EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 0);
    EXPECT_EQ(replay.notch_freqs_hz(YAW, freqs), 2);
    // the single frequency is not that of a peak without a signal. A vehicle with motors gets zero
    // here when the FFT is after the other filters, or the estimate from the throttle
    replay.set_peaks(PITCH, 0b010, 160, 260, 360, 300);
    EXPECT_FLOAT_EQ(replay.fft->get_weighted_noise_center_freq_hz(), MIN_HZ);
    replay.set_peaks(PITCH, 0, 160, 260, 360, 300);
    EXPECT_EQ(replay.notch_freqs_hz(PITCH, freqs), 0);
    EXPECT_EQ(replay.notch_freqs_hz(YAW, freqs), 0);
    EXPECT_FLOAT_EQ(replay.fft->get_weighted_noise_center_freq_hz(), MIN_HZ);
}

/*
  yaw has the notches of roll and pitch together. With the option to leave it out it has none, and the
  other two axes are as without the option. That its frames are not run is tested in the autotest
 */
TEST(GyroFFTTracking, YawLeftOut)
{
    for (uint32_t no_yaw : { 0U, OPTION_NO_YAW }) {
        ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS | no_yaw);
        replay.set_line(ROLL, 0, 180, 1.5f);
        replay.set_line(PITCH, 0, 260, 1.5f);
        replay.set_line(YAW, 0, 330, 1.5f);
        replay.run(SETTLE_FRAMES);

        float notches[NUM_PEAKS];
        EXPECT_EQ(replay.notch_freqs_hz(ROLL, notches), 1U);
        EXPECT_NEAR(notches[0], 180, 2);
        EXPECT_EQ(replay.notch_freqs_hz(PITCH, notches), 1U);
        EXPECT_NEAR(notches[0], 260, 2);
        if (no_yaw != 0) {
            EXPECT_EQ(replay.stage_freqs_hz(YAW, notches), 0U);
        } else {
            EXPECT_GE(replay.notch_freqs_hz(YAW, notches), 1U);
        }
    }
}

/*
  an axis whose last FFT frame is older than five frame times is not healthy and gets no notch, whatever
  its peaks were in that frame
 */
TEST(GyroFFTTracking, StaleAxis)
{
    for (const bool fixed_peaks : {false, true}) {
        ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
        float freqs[NUM_PEAKS];

        replay.set_line(ROLL, 0, 250, 2);
        replay.set_line(PITCH, 0, 300, 2);
        replay.run(40);
        ASSERT_EQ(replay.health(ROLL), 1);
        ASSERT_EQ(replay.notch_freqs_hz(ROLL, freqs), 1);
        ASSERT_EQ(replay.notch_freqs_hz(PITCH, freqs), 1);

        replay.set_stale(ROLL);
        EXPECT_EQ(replay.health(ROLL), 0);
        EXPECT_EQ(replay.notch_freqs_hz(ROLL, freqs), 0);
        EXPECT_EQ(replay.health(PITCH), 1);
        EXPECT_EQ(replay.notch_freqs_hz(PITCH, freqs), 1);
        EXPECT_NEAR(freqs[0], 300, 1);
        if (fixed_peaks) {
            // yaw has the peaks of roll and pitch, here the one of pitch
            EXPECT_EQ(replay.notch_freqs_hz(YAW, freqs), 1);
            EXPECT_NEAR(freqs[0], 300, 1);
        }
    }
}

/*
  the cutoff of the filter on the frequency of the peaks. Fixed peaks are smoothed less than motor noise
  after the filters, by a default or as the parameter says. Without the option the parameter is not used
 */
TEST(GyroFFTTracking, PeakFilter)
{
    const float frame_rate_hz = float(SAMPLE_RATE_HZ) / (WINDOW_SIZE / 4);

    {
        ReplayGyroFFT replay(OPTION_POST_FILTER);
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.048f);
        replay.set_peak_filter(20);
        replay.run();
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.048f);
    }
    {
        // the FFT before the filters has the highest cutoff with and without the option
        ReplayGyroFFT replay(OPTION_FIXED_PEAKS);
        replay.run();
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.48f);
    }
    {
        ReplayGyroFFT replay(OPTION_POST_FILTER | OPTION_FIXED_PEAKS);
        replay.run();
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.144f);
        // a change of the parameter is taken up with the next frame
        replay.set_peak_filter(20);
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.144f);
        replay.run();
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), 20);
        // limited to what the filter can do, and to the cutoff without the option
        replay.set_peak_filter(1000);
        replay.run();
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.48f);
        replay.set_peak_filter(0.01f);
        replay.run();
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.048f);
        replay.set_peak_filter(2);
        replay.run();
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.048f);
        replay.set_peak_filter(-5);
        replay.run();
        EXPECT_FLOAT_EQ(replay.peak_filter_hz(), frame_rate_hz * 0.144f);
    }

    // a signal that moves by 125Hz per second, the peak is the closer behind it the higher the cutoff.
    // 3Hz is what motor noise after the filters is smoothed with
    float lag_hz[2][3] {};
    const float cutoff_hz[3] { 3, 0, 30 };
    for (const bool fixed_peaks : {false, true}) {
        for (uint8_t i = 0; i < 3; i++) {
            ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0));
            replay.set_peak_filter(cutoff_hz[i]);
            float freq_hz = 200;
            replay.set_line(ROLL, 0, freq_hz, 2);
            replay.run(40);
            for (uint16_t frame = 0; frame < 60; frame++) {
                freq_hz += 2;
                replay.set_line(ROLL, 0, freq_hz, 2);
                replay.run();
            }
            lag_hz[fixed_peaks][i] = freq_hz - replay.peak_freq_hz(ROLL, 0);
        }
    }
    EXPECT_GT(lag_hz[true][0], lag_hz[true][1] + 2);
    EXPECT_GT(lag_hz[true][1], lag_hz[true][2] + 0.5f);
    EXPECT_GT(lag_hz[true][2], 0);
    // without the option the parameter changes nothing
    EXPECT_FLOAT_EQ(lag_hz[false][0], lag_hz[false][1]);
    EXPECT_FLOAT_EQ(lag_hz[false][0], lag_hz[false][2]);
    EXPECT_FLOAT_EQ(lag_hz[false][0], lag_hz[true][0]);
}

/*
  the self-test at arming runs single tones through the tracking, also one in the first bin of the range
 */
TEST(GyroFFTTracking, SelfTest)
{
    for (const uint16_t min_hz : {50, 110, 165}) {
        for (const uint16_t window_size : {64, 128, 256}) {
            for (const bool fixed_peaks : {false, true}) {
                ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0), window_size, min_hz);
                EXPECT_LE(replay.self_test(), MAX(replay.bin_resolution_hz() * 0.5f, 1));
            }
        }
    }
    // a range that starts below the first bin, which is then the start bin as well
    for (const bool fixed_peaks : {false, true}) {
        ReplayGyroFFT replay(OPTION_POST_FILTER | (fixed_peaks ? OPTION_FIXED_PEAKS : 0), 64, 20, 3200);
        EXPECT_LE(replay.self_test(), MAX(replay.bin_resolution_hz() * 0.5f, 1));
    }
}

#endif // HAL_GYROFFT_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL

AP_GTEST_MAIN()
