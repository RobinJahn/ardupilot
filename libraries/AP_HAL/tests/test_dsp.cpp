#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/DSP.h>
#include <AP_Math/AP_Math.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if HAL_WITH_DSP && CONFIG_HAL_BOARD == HAL_BOARD_SITL
/*
  feed single tones through the FFT and check the frequency that is
  interpolated for the peak
 */
TEST(DSPTest, ToneFrequency)
{
    const uint16_t sample_rate_hz = 4000;
    const uint16_t min_hz = 110;
    const uint16_t max_hz = 420;
    const float amplitude = 100;

    for (const uint16_t window_size : {64, 128, 256}) {
        AP_HAL::DSP::FFTWindowState *state = hal.dsp->fft_init(window_size, sample_rate_hz);
        ASSERT_NE(state, nullptr);

        const float resolution_hz = state->_bin_resolution;
        const uint16_t start_bin = floorf(min_hz / resolution_hz);
        const uint16_t end_bin = ceilf(max_hz / resolution_hz);

        FloatBuffer samples(window_size);
        float max_error_hz = 0;

        // tones at all positions between bins and at eight phases
        for (float freq_hz = min_hz + resolution_hz; freq_hz <= max_hz - resolution_hz; freq_hz += 0.5f) {
            for (uint8_t phase = 0; phase < 8; phase++) {
                samples.clear();
                for (uint16_t i = 0; i < window_size; i++) {
                    samples.push(amplitude * sinf(2 * M_PI * freq_hz * i / sample_rate_hz + phase * M_PI / 4));
                }
                hal.dsp->fft_start(state, samples, 0);
                hal.dsp->fft_analyse(state, start_bin, end_bin, 0.25f);
                max_error_hz = MAX(max_error_hz, fabsf(state->_peak_data[AP_HAL::DSP::CENTER]._freq_hz - freq_hz));
            }
        }

        // an estimator for data without a window is off by a fifth of a bin here
        EXPECT_LT(max_error_hz, resolution_hz * 0.025f);

        delete state;
    }
}
#endif // HAL_WITH_DSP && CONFIG_HAL_BOARD == HAL_BOARD_SITL

AP_GTEST_MAIN()
