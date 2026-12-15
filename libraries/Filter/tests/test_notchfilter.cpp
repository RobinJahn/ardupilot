#include <AP_gtest.h>

#include <Filter/Filter.h>
#include <Filter/NotchFilter.h>
#include <Filter/HarmonicNotchFilter.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static double ratio_to_dB(double ratio)
{
    return 10*log(ratio);
}

/*
  test if a reset of a notch filter results in no glitch in the following samples
  with constant input
 */
TEST(NotchFilterTest, ResetTest)
{
    NotchFilter<float> filter;
    filter.init(1000, 60, 33, 41);
    const float const_sample = -0.512;
    filter.reset();
    for (uint32_t i=0; i<100; i++) {
        float v = filter.apply(const_sample);
        EXPECT_FLOAT_EQ(v, const_sample);
    }
}

/*
  test with a sine input
 */
TEST(NotchFilterTest, SineTest)
{
    NotchFilter<float> filter;
    const float test_freq = 47;
    const float attenuation_dB = 43;
    const float rate_hz = 2000;
    const double dt = 1.0 / rate_hz;
    const uint32_t period_samples = rate_hz / test_freq;
    const uint32_t periods = 1000;
    const float test_amplitude = 0.7;
    const float expected_ratio = powf(10, (attenuation_dB/2)/10.0);
    double integral1_in = 0;
    double integral1_out = 0;
    double integral2_in = 0;
    double integral2_out = 0;
    filter.init(rate_hz, test_freq, test_freq*0.5, attenuation_dB);
    filter.reset();
    for (uint32_t i=0; i<periods * period_samples; i++) {
        const double t = i * dt;
        const double sample = sin(test_freq * t * 2 * M_PI) * test_amplitude;
        const float v = filter.apply(sample);
        if (i >= 2*period_samples) {
            integral1_in += sample * dt;
            integral2_in += fabsF(sample) * dt;
            integral1_out += v * dt;
            integral2_out += fabsF(v) * dt;
        }
    }

    // we expect both absolute integrals to be zero
    EXPECT_LE(fabsF(integral1_in), 0.01);
    EXPECT_LE(fabsF(integral1_out), 0.01);

    // we expect the output abs integral to be smaller than input
    // integral by the attenuation
    const float ratio1 = integral2_in / integral2_out;
    ::printf("ratio1=%f expected_ratio=%f\n", ratio1, expected_ratio);
    const float err_pct = 100 * fabsF(ratio1 - expected_ratio) / ratio1;
    EXPECT_LE(err_pct, 1);
}

/*
  test attentuation versus frequency
  This is a way to get a graph of the attenuation and phase lag for a complex filter setup
 */
TEST(NotchFilterTest, HarmonicNotchTest)
{
    const uint8_t num_test_freq = 150;
    const uint8_t harmonics = 15;
    const float base_freq = 46;
    const float bandwidth = base_freq/2;
    const float attenuation_dB = 60;
    // number of identical filters chained together, simulating
    // usage of per-motor notch filtering
    const uint8_t chained_filters = 8;
    const uint16_t rate_hz = 2000;
    const uint32_t samples = 50000;
    const float test_amplitude = 0.7;
    const double dt = 1.0 / rate_hz;

    HarmonicNotchFilter<float> filters[num_test_freq][chained_filters] {};
    struct {
        double in;
        double out;
        double last_in;
        double last_out;
        uint32_t last_crossing;
        uint32_t total_lag_samples;
        uint32_t lag_count;
        float get_lag_degrees(const float freq) const {
            const float lag_avg = total_lag_samples/float(lag_count);
            return (360.0 * lag_avg * freq) / rate_hz;
        }
    } integrals[num_test_freq] {};

    for (uint8_t i=0; i<num_test_freq; i++) {
        for (uint8_t c=0; c<chained_filters; c++) {
            auto &f = filters[i][c];
            HarmonicNotchFilterParams notch_params {};
            notch_params.set_options(uint16_t(HarmonicNotchFilterParams::Options::TreatLowAsMin) |
                                     uint16_t(HarmonicNotchFilterParams::Options::DoubleNotch));
            notch_params.set_attenuation(attenuation_dB);
            notch_params.set_bandwidth_hz(bandwidth);
            notch_params.set_center_freq_hz(base_freq);
            notch_params.set_freq_min_ratio(1.0);
            f.allocate_filters(1, harmonics, notch_params.num_composite_notches());
            f.init(rate_hz, notch_params);
            f.update(base_freq);
        }
    }

    for (uint32_t s=0; s<samples; s++) {
        const double t = s * dt;

        for (uint8_t i=0; i<num_test_freq; i++) {
            const float freq = i+1;
            const double sample = sin(freq * t * 2 * M_PI) * test_amplitude;
            float v = sample;
            for (uint8_t c=0; c<chained_filters; c++) {
                auto &f = filters[i][c];
                v = f.apply(v);
            }
            if (s >= s/10) {
                integrals[i].in += fabsF(sample) * dt;
                integrals[i].out += fabsF(v) * dt;
            }
            if (sample >= 0 && integrals[i].last_in < 0) {
                integrals[i].last_crossing = s;
            }
            if (v >= 0 && integrals[i].last_out < 0 && integrals[i].last_crossing != 0) {
                integrals[i].total_lag_samples += s - integrals[i].last_crossing;
                integrals[i].lag_count++;
            }
            integrals[i].last_in = sample;
            integrals[i].last_out = v;
        }
    }
    const char *csv_file = "harmonicnotch_test.csv";
    FILE *f = fopen(csv_file, "w");
    fprintf(f, "Freq(Hz),Ratio,Lag(deg)\n");
    for (uint8_t i=0; i<num_test_freq; i++) {
        const float freq = i+1;
        const float lag_degrees = integrals[i].get_lag_degrees(freq);
        fprintf(f, "%.3f,%f,%f\n", freq, integrals[i].out/integrals[i].in, lag_degrees);
    }
    fclose(f);
    printf("Wrote %s\n", csv_file);
    ::printf("Lag at 1Hz %.2f degrees\n", integrals[0].get_lag_degrees(1));
    ::printf("Lag at 2Hz %.2f degrees\n", integrals[1].get_lag_degrees(2));
    ::printf("Lag at 5Hz %.2f degrees\n", integrals[4].get_lag_degrees(5));
    ::printf("Lag at 10Hz %.2f degrees\n", integrals[9].get_lag_degrees(10));
    EXPECT_NEAR(integrals[0].get_lag_degrees(1), 11.0, 0.5);
    EXPECT_NEAR(integrals[1].get_lag_degrees(2), 22.03, 0.5);
    EXPECT_NEAR(integrals[4].get_lag_degrees(5), 55.23, 0.5);
    EXPECT_NEAR(integrals[9].get_lag_degrees(10), 112.23, 0.5);
}


/*
  calculate attenuation and phase lag for a single harmonic notch filter
 */
static void test_one_filter(float base_freq, float attenuation_dB,
                            float bandwidth, float test_freq, float source_freq,
                            uint16_t harmonics, uint16_t options,
                            float &phase_lag, float &out_attenuation_dB)
{
    const uint16_t rate_hz = 2000;
    const uint32_t samples = 50000;
    const float test_amplitude = 1.0;
    const double dt = 1.0 / rate_hz;

    HarmonicNotchFilter<float> filter {};
    struct {
        double last_in;
        double last_out;
        double v_max;
        double last_crossing;
        double total_lag_samples;
        uint32_t lag_count;
        float get_lag_degrees(const float freq) const {
            const float lag_avg = total_lag_samples/float(lag_count);
            return (360.0 * lag_avg * freq) / rate_hz;
        }
    } integral {};

    auto &f = filter;


    HarmonicNotchFilterParams notch_params {};
    notch_params.set_options(options);
    notch_params.set_attenuation(attenuation_dB);
    notch_params.set_bandwidth_hz(bandwidth);
    notch_params.set_center_freq_hz(base_freq);
    notch_params.set_freq_min_ratio(1.0);
    f.allocate_filters(1, harmonics, notch_params.num_composite_notches());
    f.init(rate_hz, notch_params);
    f.update(source_freq);

    for (uint32_t s=0; s<samples; s++) {
        const double t = s * dt;

        const double sample = sin(test_freq * t * 2 * M_PI) * test_amplitude;
        float v = sample;
        v = f.apply(v);
        if (s >= samples/10) {
            integral.v_max = MAX(integral.v_max, v);
        }
        if (sample >= 0 && integral.last_in < 0) {
            // Always interpolating the value at 0.0
            // crossing happened some fraction before the current sample
            // result in the range -1.0 to 0.0
            // linear interpolation: ((0.0 - last_in) / (sample - last_in)) - 1.0 is the same as:
            // sample / (last_in - sample)
            integral.last_crossing = (double)s + (sample / (integral.last_in - sample));
        }
        if (v >= 0 && integral.last_out < 0 && integral.last_crossing > 0) {
            const double crossing = (double)s + (v / (integral.last_out - v));
            integral.total_lag_samples += crossing - integral.last_crossing;
            integral.lag_count++;
        }
        integral.last_in = sample;
        integral.last_out = v;
        f.update(source_freq);
    }
    phase_lag = integral.get_lag_degrees(test_freq);
    out_attenuation_dB = ratio_to_dB(integral.v_max/test_amplitude);
}

/*
  test the test_one_filter function
 */
TEST(NotchFilterTest, HarmonicNotchTest2)
{
    const float min_freq = 1.0;
    const float max_freq = 200;
    const uint16_t steps = 2000;

    const char *csv_file = "harmonicnotch_test2.csv";
    FILE *f = fopen(csv_file, "w");
    fprintf(f, "Freq(Hz),Attenuation(dB),Lag(deg)\n");

    for (uint16_t i=0; i<steps; i++) {
        float attenuation_dB, phase_lag;
        const float test_freq = min_freq + i*(max_freq-min_freq)/steps;
        test_one_filter(50, 30, 25, test_freq, 50, 3, uint16_t(HarmonicNotchFilterParams::Options::TripleNotch), phase_lag, attenuation_dB);
        fprintf(f, "%.3f,%f,%f\n", test_freq, attenuation_dB, phase_lag);
    }
    fclose(f);
}

/*
  test behaviour with TreatLowAsMin, we expect attenuation to decrease
  as we get close to zero source frequency and phase lag to approach
  zero
 */
TEST(NotchFilterTest, HarmonicNotchTest3)
{
    const float min_freq = 1.0;
    const float max_freq = 200;
    const uint16_t steps = 1000;

    const char *csv_file = "harmonicnotch_test3.csv";
    FILE *f = fopen(csv_file, "w");
    fprintf(f, "Freq(Hz),Attenuation1(dB),Lag1(deg),Attenuation2(dB),Lag2(deg)\n");

    const float source_freq = 35;
    for (uint16_t i=0; i<steps; i++) {
        float attenuation_dB1, phase_lag1;
        float attenuation_dB2, phase_lag2;
        const float test_freq = min_freq + i*(max_freq-min_freq)/steps;
        // first with TreatLowAsMin
        test_one_filter(50, 30, 25, test_freq, source_freq, 1, uint16_t(HarmonicNotchFilterParams::Options::TreatLowAsMin),
                        phase_lag1,
                        attenuation_dB1);
        // and without
        test_one_filter(50, 30, 25, test_freq, source_freq, 1, 0,
                        phase_lag2,
                        attenuation_dB2);
        fprintf(f, "%.3f,%f,%f,%f,%f\n", test_freq, attenuation_dB1, phase_lag1, attenuation_dB2, phase_lag2);

        // the phase lag with the attenuation adjustment should not be
        // more than without for frequencies below min freq
        if (test_freq < 50) {
            EXPECT_LE(phase_lag2, phase_lag1);
        }
    }
    fclose(f);
}

/*
  show the progress of a multi-harmonic notch as the source frequency drops below the min frequency
 */
TEST(NotchFilterTest, HarmonicNotchTest4)
{
    const float min_freq = 1.0;
    const float max_freq = 250;
    const uint16_t steps = 1000;

    const char *csv_file = "harmonicnotch_test4.csv";
    FILE *f = fopen(csv_file, "w");
    fprintf(f, "Freq(Hz),60Hz(dB),50Hz(dB),40Hz(dB),30Hz(dB),20Hz(dB),10Hz(dB),0Hz(dB)\n");

    for (uint16_t i=0; i<steps; i++) {
        float phase_lag;
        const float source_freq[7] { 60, 50, 40, 30, 20, 10, 0 };
        float attenuations[7];
        const float test_freq = min_freq + i*(max_freq-min_freq)/steps;
        for (uint8_t F = 0; F < ARRAY_SIZE(source_freq); F++) {
            test_one_filter(50, 30, 25, test_freq, source_freq[F], 15, 0,
                            phase_lag,
                            attenuations[F]);
        }
        fprintf(f, "%.3f,%f,%f,%f,%f,%f,%f,%f\n",
                test_freq,
                attenuations[0], attenuations[1], attenuations[2],
                attenuations[3], attenuations[4], attenuations[5],
                attenuations[6]);
    }
    fclose(f);
}

/*
  show phase lag versus attenuation
 */
TEST(NotchFilterTest, HarmonicNotchTest5)
{
    const float min_attenuation = 0;
    const float max_attenuation = 50;
    const uint16_t steps = 200;

    const char *csv_file = "harmonicnotch_test5.csv";
    FILE *f = fopen(csv_file, "w");
    fprintf(f, "Attenuation(dB),Lag(10Hz),Lag(20Hz),Lag(30Hz),Lag(40Hz),Lag(50Hz),Lag(60Hz),Lag(70Hz)\n");

    for (uint16_t i=0; i<steps; i++) {
        const float test_freq[7] { 10, 20, 30, 40, 50, 60, 70 };
        float phase_lags[7];
        float attenuations[7];
        const float test_attenuation = min_attenuation + i*(max_attenuation-min_attenuation)/steps;
        for (uint8_t F = 0; F < ARRAY_SIZE(test_freq); F++) {
            test_one_filter(60, test_attenuation, 60, test_freq[F], 50, 1, 0,
                            phase_lags[F],
                            attenuations[F]);
        }
        fprintf(f, "%.3f,%f,%f,%f,%f,%f,%f,%f\n",
                test_attenuation,
                phase_lags[0], phase_lags[1], phase_lags[2],
                phase_lags[3], phase_lags[4], phase_lags[5],
                phase_lags[6]);
    }
    fclose(f);
}

/*
  test that a composite notch which needs more filters than
  HAL_HNF_MAX_FILTERS stays inside the filter array.

  update() checks that there is a spare filter once per harmonic, but
  then writes one filter per notch of the composite, so a filter count
  clamped to a value which is not a whole number of composites runs off
  the end of the array.  Neither 78 nor 39 is a multiple of 5.
 */
TEST(NotchFilterTest, HarmonicNotchMaxFilters)
{
    const uint16_t rate_hz = 2000;
    // the fundamental and the third harmonic
    const uint16_t harmonics = 5;
    // more sources than were allocated for, as happens when ESC
    // telemetry arrives from more ESCs than there are motors.  This is
    // INS_MAX_NOTCHES, the most AP_InertialSensor will ever pass in
    const uint8_t num_centers = 12;

    HarmonicNotchFilterParams notch_params {};
    notch_params.set_options(uint16_t(HarmonicNotchFilterParams::Options::QuintupleNotch));
    notch_params.set_attenuation(30);
    notch_params.set_bandwidth_hz(25);
    notch_params.set_center_freq_hz(50);
    notch_params.set_freq_min_ratio(1.0);

    HarmonicNotchFilter<float> filter {};
    filter.allocate_filters(4, harmonics, notch_params.num_composite_notches());
    filter.init(rate_hz, notch_params);

    float centers[num_centers];
    for (uint8_t i=0; i<num_centers; i++) {
        centers[i] = 50 + i;
    }
    filter.update(num_centers, centers);

    // run a sample through so that any filter written past the end of
    // the array is used as well as written
    filter.apply(1.0);
}

/*
  run a harmonic notch over a slow, large signal and return the largest
  difference between output and input. None of the notches is near the
  signal, so the output should follow the input. With change_count the
  number of notch centres changes every 0.1s, as it does when the notch
  follows FFT peaks that come and go
 */
static float harmonic_notch_passband_error(uint16_t harmonics, uint16_t options, bool change_count)
{
    const uint16_t rate_hz = 4000;
    const float signal_freq_hz = 3;
    const float signal_amplitude = 200;
    const float centers[3] { 145, 200, 280 };
    const uint8_t num_centers[] { 3, 2, 3, 1, 3, 0, 3, 2, 1, 2, 3 };
    const uint32_t phase_samples = rate_hz / 10;
    // the notch centres are updated at 400Hz
    const uint32_t update_interval = 10;

    HarmonicNotchFilterParams notch_params {};
    notch_params.set_options(options | uint16_t(HarmonicNotchFilterParams::Options::DynamicHarmonic));
    notch_params.set_attenuation(40);
    notch_params.set_bandwidth_hz(36);
    notch_params.set_center_freq_hz(110);
    notch_params.set_freq_min_ratio(1.0);

    HarmonicNotchFilter<float> filter {};
    filter.allocate_filters(ARRAY_SIZE(centers), harmonics, notch_params.num_composite_notches());
    filter.init(rate_hz, notch_params);
    // start all filters from the first sample
    filter.update(ARRAY_SIZE(centers), centers);
    filter.reset();

    float max_err = 0;
    uint32_t n = 0;
    for (const uint8_t count : num_centers) {
        for (uint32_t i=0; i<phase_samples; i++, n++) {
            if (i % update_interval == 0) {
                filter.update(change_count ? count : ARRAY_SIZE(centers), centers);
            }
            const float sample = signal_amplitude * sinf(2 * M_PI * signal_freq_hz * n / rate_hz);
            const float v = filter.apply(sample);
            max_err = MAX(max_err, fabsf(v - sample));
        }
    }
    return max_err;
}

/*
  test that a notch which is switched back on does not start from the
  state it had when it last ran. A notch doing that rings with an
  amplitude of the change in the input since then, here up to 50 times
  the error of the notches which stay on
 */
TEST(NotchFilterTest, HarmonicNotchCountChangeTest)
{
    const uint16_t triple = uint16_t(HarmonicNotchFilterParams::Options::TripleNotch);
    // single notch per centre
    EXPECT_LT(harmonic_notch_passband_error(1, 0, true), 1.2 * harmonic_notch_passband_error(1, 0, false));
    // triple notch per centre
    EXPECT_LT(harmonic_notch_passband_error(1, triple, true), 1.2 * harmonic_notch_passband_error(1, triple, false));
    // first and second harmonic of each centre
    EXPECT_LT(harmonic_notch_passband_error(3, 0, true), 1.2 * harmonic_notch_passband_error(3, 0, false));
}

/*
  check that a notch which is switched off stops filtering and that it
  filters again once it is switched back on
 */
TEST(NotchFilterTest, HarmonicNotchReenableTest)
{
    const uint16_t rate_hz = 4000;
    const float tone_amplitude = 10;
    const float centers[3] { 145, 200, 280 };
    // the tone sits on the third notch
    const float tone_freq_hz = centers[2];
    // phases of 0.2s each with this many notch centres
    const uint8_t num_centers[] { 3, 2, 3 };
    const uint32_t phase_samples = rate_hz / 5;
    const uint32_t update_interval = 10;

    HarmonicNotchFilterParams notch_params {};
    notch_params.set_options(uint16_t(HarmonicNotchFilterParams::Options::DynamicHarmonic));
    notch_params.set_attenuation(40);
    notch_params.set_bandwidth_hz(36);
    notch_params.set_center_freq_hz(110);
    notch_params.set_freq_min_ratio(1.0);

    HarmonicNotchFilter<float> filter {};
    filter.allocate_filters(ARRAY_SIZE(centers), 1, notch_params.num_composite_notches());
    filter.init(rate_hz, notch_params);

    // largest output in the second half of each phase
    float v_max[ARRAY_SIZE(num_centers)] {};
    uint32_t n = 0;
    for (uint8_t p=0; p<ARRAY_SIZE(num_centers); p++) {
        for (uint32_t i=0; i<phase_samples; i++, n++) {
            if (i % update_interval == 0) {
                filter.update(num_centers[p], centers);
            }
            const float v = filter.apply(tone_amplitude * sinf(2 * M_PI * tone_freq_hz * n / rate_hz));
            if (i >= phase_samples / 2) {
                v_max[p] = MAX(v_max[p], fabsf(v));
            }
        }
    }
    // 40dB of attenuation leaves a hundredth of the tone
    EXPECT_LT(v_max[0], tone_amplitude * 0.02);
    // the other two notches pass most of it
    EXPECT_GT(v_max[1], tone_amplitude * 0.8);
    EXPECT_LT(v_max[2], tone_amplitude * 0.02);
}

AP_GTEST_MAIN()
