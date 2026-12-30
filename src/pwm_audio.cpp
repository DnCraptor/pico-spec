#include <hardware/pwm.h>
#include <pico/multicore.h>
#include <pico/stdlib.h>
#include <pico/time.h>

#include "audio.h"
#include "pwm_audio.h"
#include "Config.h"
#include "BoardPins.h"
#include "Debug.h"
#include "Subsystem.h"
#ifdef USE_GS
#include "GS/GS.h"
#endif
#include "LoadWavStream.h"
#include "PinSerialData_595.h"
#if !PICO_RP2040 && defined(VGA_HDMI)
#include "hdmi.h"
#endif
#ifdef PCM5122_I2S_DATA
#include "pcm5122_init.h"
#endif

// connection is possible 00->00 (external pull down)
static int test_0000_case(uint32_t pin0, uint32_t pin1, int res) {
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_OUT);
    sleep_ms(33);
    gpio_put(pin0, 1);

    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_down(pin1); /// external pulled down (so, just to ensure)
    sleep_ms(33);
    if ( gpio_get(pin1) ) { // 1 -> 1, looks really connected
        res |= (1 << 5) | 1;
    }
    gpio_deinit(pin0);
    gpio_deinit(pin1);
    return res;
}

// connection is possible 01->01 (no external pull up/down)
static int test_0101_case(uint32_t pin0, uint32_t pin1, int res) {
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_OUT);
    sleep_ms(33);
    gpio_put(pin0, 1);

    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_down(pin1);
    sleep_ms(33);
    if ( gpio_get(pin1) ) { // 1 -> 1, looks really connected
        res |= (1 << 5) | 1;
    }
    gpio_deinit(pin0);
    gpio_deinit(pin1);
    return res;
}

// connection is possible 11->11 (externally pulled up)
static int test_1111_case(uint32_t pin0, uint32_t pin1, int res) {
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_OUT);
    sleep_ms(33);
    gpio_put(pin0, 0);

    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_up(pin1); /// external pulled up (so, just to ensure)
    sleep_ms(33);
    if ( !gpio_get(pin1) ) { // 0 -> 0, looks really connected
        res |= 1;
    }
    gpio_deinit(pin0);
    gpio_deinit(pin1);
    return res;
}

extern "C" int testPins(uint32_t pin0, uint32_t pin1) {
    int res = 0b000000;
    /// do not try to test butter psram this way
#ifdef BUTTER_PSRAM_GPIO
    if (pin0 == BUTTER_PSRAM_GPIO || pin1 == BUTTER_PSRAM_GPIO) return res;
#endif
    #if defined(PICO_DEFAULT_LED_PIN) && PICO_DEFAULT_LED_PIN != 255
    if (pin0 == PICO_DEFAULT_LED_PIN || pin1 == PICO_DEFAULT_LED_PIN) return res; // LED
    #endif
    if (pin0 == 23 || pin1 == 23) return res; // SMPS Power
    if (pin0 == 24 || pin1 == 24) return res; // VBus sense
    // try pull down case (passive)
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_IN);
    gpio_pull_down(pin0);
    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_down(pin1);
    sleep_ms(33);
    int pin0vPD = gpio_get(pin0);
    int pin1vPD = gpio_get(pin1);
    gpio_deinit(pin0);
    gpio_deinit(pin1);
    /// try pull up case (passive)
    gpio_init(pin0);
    gpio_set_dir(pin0, GPIO_IN);
    gpio_pull_up(pin0);
    gpio_init(pin1);
    gpio_set_dir(pin1, GPIO_IN);
    gpio_pull_up(pin1);
    sleep_ms(33);
    int pin0vPU = gpio_get(pin0);
    int pin1vPU = gpio_get(pin1);
    gpio_deinit(pin0);
    gpio_deinit(pin1);

    res = (pin0vPD << 4) | (pin0vPU << 3) | (pin1vPD << 2) | (pin1vPU << 1);

    if (pin0vPD == 1) {
        if (pin0vPU == 1) { // pin0vPD == 1 && pin0vPU == 1
            if (pin1vPD == 1) { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 1
                if (pin1vPU == 1) { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 1 && pin1vPU == 1
                    // connection is possible 11->11 (externally pulled up)
                    return test_1111_case(pin0, pin1, res);
                } else { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 1 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            } else { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 0
                if (pin1vPU == 1) { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 0 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 1 && pin0vPU == 1 && pin1vPD == 0 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            }
        } else {  // pin0vPD == 1 && pin0vPU == 0
            if (pin1vPD == 1) { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 1
                if (pin1vPU == 1) { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 1 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 1 && pin1vPU == 0
                    // connection is possible 10->10 (pulled up on down, and pulled down on up?)
                    return res |= (1 << 5) | 1; /// NOT SURE IT IS POSSIBLE TO TEST SUCH CASE (TODO: think about real cases)
                }
            } else { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 0
                if (pin1vPU == 1) { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 0 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 1 && pin0vPU == 0 && pin1vPD == 0 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            }
        }
    } else { // pin0vPD == 0
        if (pin0vPU == 1) { // pin0vPD == 0 && pin0vPU == 1
            if (pin1vPD == 1) { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 1
                if (pin1vPU == 1) { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 1 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 1 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            } else { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 0
                if (pin1vPU == 1) { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 0 && pin1vPU == 1
                    // connection is possible 01->01 (no external pull up/down)
                    return test_0101_case(pin0, pin1, res);
                } else { // pin0vPD == 0 && pin0vPU == 1 && pin1vPD == 0 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            }
        } else {  // pin0vPD == 0 && pin0vPU == 0
            if (pin1vPD == 1) { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 1
                if (pin1vPU == 1) { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 1 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 1 && pin1vPU == 0
                    // connection is impossible
                    return res;
                }
            } else { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 0
                if (pin1vPU == 1) { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 0 && pin1vPU == 1
                    // connection is impossible
                    return res;
                } else { // pin0vPD == 0 && pin0vPU == 0 && pin1vPD == 0 && pin1vPU == 0
                    // connection is possible 00->00 (externally pulled down)
                    return test_0000_case(pin0, pin1, res);
                }
            }
        }
    }
    return res;
}

#define VOLUME_0DB          (16)

static volatile uint8_t vol = VOLUME_0DB;
uint8_t link_i2s_code = 0xFF;
bool is_i2s_enabled = false;

esp_err_t pwm_audio_set_volume(int8_t volume) {
    if (volume < -VOLUME_0DB) {
        vol = 0;
        return ESP_OK;
    }
    if (volume > VOLUME_0DB) {
        volume = VOLUME_0DB;
    }
    vol = volume + VOLUME_0DB;
    return ESP_OK;
}

// return next buffer
volatile int16_t* pcm_end_callback(volatile size_t* size) {
    *size = 0;
    return NULL;
}

static int16_t buff_L[640] = { 0 };
static int16_t buff_R[640] = { 0 };
static repeating_timer_t m_timer = { 0 };
static volatile size_t m_off = 0; // in 16-bit words
static volatile size_t m_size = 0; // 16-bit values prepared (available)

esp_err_t __not_in_flash_func(pwm_audio_write)(
    uint8_t *bufL,
    uint8_t *bufR,
    size_t len,
    size_t* bytes_written,
    uint32_t wait_ms
) {
    uint32_t vol8 = (uint32_t)(vol + Config::audio_boost) << 3;
    for (size_t i = 0; i < len; ++i) {
        int32_t vL = (int32_t)bufL[i] * (int32_t)vol8;
        int32_t vR = (int32_t)bufR[i] * (int32_t)vol8;
        buff_L[i] = vL > 32767 ? 32767 : (int16_t)vL;
        buff_R[i] = vR > 32767 ? 32767 : (int16_t)vR;
    }
    m_off = 0;
    m_size = len;
    if (bytes_written) *bytes_written = len;
    return ESP_OK;
}

//------------------------------------------------------------
static i2s_config_t i2s_config = {
		.sample_freq = 31250, 
		.channel_count = 2,
        .data_pin = I2S_DATA_PIO,
        .bck_pin = I2S_BCK_PIO,
        .lck_pin = I2S_LCK_PIO,
		.pio = pio1,
		.sm = 0,
        .dma_channel = 0,
        .dma_trans_count = 0,
        .dma_buf = NULL,
        .volume = 0,
        .program_offset = 0
	};

#ifdef PCM5122_I2S_DATA
static bool pcm5122_detected = false;
#endif

static void PWM_init_pin(uint8_t pinN, uint16_t max_lvl) {
    pwm_config config = pwm_get_default_config();
    gpio_set_function(pinN, GPIO_FUNC_PWM);
    pwm_config_set_clkdiv(&config, 1.0);
    pwm_config_set_wrap(&config, max_lvl); // MAX PWM value
    pwm_init(pwm_gpio_to_slice_num(pinN), &config, true);
}

#ifdef LOAD_WAV_PIO
void inInit(uint gpio) {
    gpio_init(gpio);
    gpio_set_dir(gpio, GPIO_IN);
    gpio_pull_up(gpio);
}
static bool hw_get_bit_LOAD() {
    uint8_t out = 0;
    out = gpio_get(LOAD_WAV_PIO);
    // valLoad=out*10;
    return out > 0;
};
#endif

bool is_hdmi_audio = false;

void init_sound() {
    // HDMI without an HDMI display, PCM5122 without its pins: fall back to autodetection.
    const bool autodetect = Config::audio_driver == 0 || Config::audio_driver == 4 || Config::audio_driver == 5;
#ifdef LOAD_WAV_PIO
    // Audio (tape) input pin — independent of the audio OUTPUT path, so init it
    // first. Must run for every output mode, including HDMI: the HDMI branch
    // below returns early, and leaving this at the end meant the input GPIO was
    // never configured in HDMI mode, breaking tape-in.
    //пин ввода звука (не инициализировать если MIDI использует тот же пин)
#if defined(PICO_RP2350) && defined(MIDI_TX_PIN) && (LOAD_WAV_PIO == MIDI_TX_PIN)
    if (Config::midi != 1 && Config::midi != 2)
#endif
    {
#if !PICO_RP2040
        if (!BoardPins::zifiOwnsPin(LOAD_WAV_PIO)) // yield WAV input pin to ZiFi
#endif
            inInit(LOAD_WAV_PIO);
    }
#endif
#if !PICO_RP2040 && defined(VGA_HDMI)
    // Buffers (~36.9 KB) are allocated/freed by HdmiAudioSubsys::apply() at
    // the next Subsystems::applyPending() — both init_sound() call sites are
    // followed by one. With the VGA output active, Data Islands can't be
    // emitted at all — don't waste the SRAM on a stale audio_driver=4 config.
    extern bool SELECT_VGA;
    is_hdmi_audio = Config::audio_driver == 4 && !SELECT_VGA;
    HdmiAudioSubsys::request(is_hdmi_audio);
    if (is_hdmi_audio) {
        Debug::log("init_sound: HDMI audio mode");
        return;
    }
#endif
#ifdef PCM5122_I2S_DATA
    // Yield I2S DATA pin to ZiFi if it owns it (skip PCM5122 → standard audio).
    if (Config::audio_driver == 5 && !BoardPins::zifiOwnsPin(PCM5122_I2S_DATA)) {
        Debug::log("init_sound: PCM5122 mode (explicit)");
        pcm5122_detected = pcm5122_init(PCM5122_I2C_SDA, PCM5122_I2C_SCL);
        Debug::log("init_sound: PCM5122 detected=%d", (int)pcm5122_detected);
        i2s_config.data_pin = PCM5122_I2S_DATA;
        i2s_config.bck_pin = PCM5122_I2S_BCK;
        i2s_config.lck_pin = PCM5122_I2S_LCK;
        is_i2s_enabled = true;
        i2s_volume(&i2s_config, 0);
        return;
    }
    if (autodetect && !BoardPins::zifiOwnsPin(PCM5122_I2S_DATA)) {
        // Auto mode: probe PCM5122 via I2C before standard testPins
        if (pcm5122_detect(PCM5122_I2C_SDA, PCM5122_I2C_SCL)) {
            Debug::log("init_sound: PCM5122 detected in auto mode");
            pcm5122_detected = true;
            pcm5122_init(PCM5122_I2C_SDA, PCM5122_I2C_SCL);
            i2s_config.data_pin = PCM5122_I2S_DATA;
            i2s_config.bck_pin = PCM5122_I2S_BCK;
            i2s_config.lck_pin = PCM5122_I2S_LCK;
            is_i2s_enabled = true;
            i2s_volume(&i2s_config, 0);
            return;
        }
    }
#endif
    // On boards that allow ZiFi's UART on the core audio output pins (MURM1_P2 can
    // put UART1 on GP26/27), yield them: skip I2S/PWM init so the UART owns the
    // pins. Audio output is sacrificed for WiFi — only when the user picked that
    // pair. The GP29 PWM path (audio_driver==3) is unaffected (different pin).
#if !PICO_RP2040
    bool zifi_owns_audio = BoardPins::zifiOwnsPin(PWM_PIN0) ||
                           BoardPins::zifiOwnsPin(I2S_DATA_PIO);
#else
    const bool zifi_owns_audio = false;
#endif
    if (Config::audio_driver == 3) {
        Init_PWM_175(TSPIN_MODE_GP29);
    } else if (zifi_owns_audio) {
        is_i2s_enabled = false; // GP26/27 belong to the ZiFi UART; no audio output
        Debug::log("init_sound: audio output pins GP%d/%d yielded to ZiFi UART",
                   PWM_PIN0, PWM_PIN1);
    } else {
        if (link_i2s_code == 0xFF) {
            if (I2S_BCK_PIO != I2S_LCK_PIO && I2S_LCK_PIO != I2S_DATA_PIO && I2S_BCK_PIO != I2S_DATA_PIO) {
                // Drain residual charge before probing: after a warm restart the
                // PWM board's RC filter caps can hold GP26/27 high, so testPins
                // reads 1 even under pull-down (code 0x1F) and falsely selects
                // I2S — PIO bitstream into the analog amp, loud distorted boot.
                gpio_init(I2S_DATA_PIO);
                gpio_set_dir(I2S_DATA_PIO, GPIO_OUT);
                gpio_put(I2S_DATA_PIO, 0);
                gpio_init(I2S_BCK_PIO);
                gpio_set_dir(I2S_BCK_PIO, GPIO_OUT);
                gpio_put(I2S_BCK_PIO, 0);
                sleep_ms(50);
                gpio_deinit(I2S_DATA_PIO);
                gpio_deinit(I2S_BCK_PIO);
                link_i2s_code = testPins(I2S_DATA_PIO, I2S_BCK_PIO);
                // A pin reading HIGH under pull-down (bits 4/2) is back-fed by
                // external circuitry, not a floating I2S input — never I2S.
                if (link_i2s_code & 0b10100) link_i2s_code = 0;
                is_i2s_enabled = link_i2s_code; // TODO: ensure
            }
        }
        if (!autodetect) {
            is_i2s_enabled = (Config::audio_driver == 2);
        }
        Debug::log("init_sound: audio_driver=%d, link_i2s=%02X, i2s_en=%d", Config::audio_driver, link_i2s_code, (int)is_i2s_enabled);
        if (is_i2s_enabled) {
            Debug::log("init_sound: I2S mode");
            i2s_volume(&i2s_config, 0);
        } else {
            Debug::log("init_sound: PWM mode, pins %d/%d", PWM_PIN0, PWM_PIN1);
            PWM_init_pin(PWM_PIN0, (1 << 8) - 1);
            PWM_init_pin(PWM_PIN1, (1 << 8) - 1);
            /// PWM_init_pin(BEEPER_PIN, (1 << 8) - 1);
        }
    }
}

#if LOAD_WAV_PIO
static LoadWavStream* lws = 0;
static repeating_timer_t m_lws_timer;
static bool lws_timer_active = false;
// Use 125000 Hz — must not match HDMI DMA rates (50Hz: 31250, 60Hz: 31500)
// to avoid phase-lock where DMA (priority 0) systematically delays every tick
#define LWS_SAMPLE_FREQ 125000

static bool __not_in_flash_func(lws_timer_callback)(repeating_timer_t *rt) {
    if (lws && Config::real_player) {
        lws->tick();
    }
    return true;
}

bool pcm_data_in(void) {
    return lws ? lws->get_in_sample() : false;
}
// reset input buffer to start on each frame started
void pwm_audio_in_frame_started(void) {
    if (!lws) {
        lws = new LoadWavStream();
        if (!lws_timer_active) {
            add_repeating_timer_us(-1000000 / LWS_SAMPLE_FREQ, lws_timer_callback, NULL, &m_lws_timer);
            lws_timer_active = true;
        }
    }
    lws->open_frame();
}
void pcm_audio_in_stop(void) {
    if (lws_timer_active) {
        cancel_repeating_timer(&m_lws_timer);
        lws_timer_active = false;
    }
    if (lws) delete lws;
    lws = 0;
}
#endif

// Running DC estimate of the mixed output, Q16 (dc_block). Reset by pcm_setup.
static int32_t s_dc_L = 0, s_dc_R = 0;

// The output coupling capacitor, modelled on the whole mix (pico-speccy 004ecb82). The ZX
// half of the mix is unipolar, so every non-silent frame rides on a pedestal, and the held
// last sample (menu, pause) freezes that pedestal as pure DC: any hole in the stream is
// then a click. One-pole, k = 255/256, ~19 Hz at 31250 — inaudible.
// Two shifts instead of a 64-bit (x << 16 - dc) >> 8: the difference of an int16 input and
// the estimate does not fit 32 bits in Q16, and RP2040's M0+ has no long multiply/shift.
static inline __attribute__((always_inline)) int32_t dc_block(int32_t s, int32_t &dc) {
    if (s < -32768) s = -32768; else if (s > 32767) s = 32767;
    dc += s * 256 - (dc >> 8);
    s -= dc >> 16;
    if (s < -32768) s = -32768; else if (s > 32767) s = 32767;
    return s;
}

static void __not_in_flash_func(pcm_call_inner)() {
    // Live GS contribution (signed offset around silence=128 × vol8).
    // Sampled here at the audio output rate (31.25 kHz) so playback tracks
    // the GS-Z80 DAC state in real time, not a pre-rendered frame buffer.
    int32_t gs_offL = 0, gs_offR = 0;
#ifdef USE_GS
    if (GS::enabled) {
#ifdef SOFTTV
        // Under SOFTTV, core1 is fully occupied by composite video rendering
        // (video_timer_callbackTV at 30 kHz), so GS::pump() runs here on core0.
        GS::pump();
#endif
        uint8_t gL, gR;
        GS::getLiveLR(gL, gR);
        uint32_t vol8 = (uint32_t)(vol + Config::audio_boost) << 3;
        gs_offL = ((int32_t)gL - 128) * (int32_t)vol8;
        gs_offR = ((int32_t)gR - 128) * (int32_t)vol8;
    }
#endif
    // The ZX half: the next buffered sample, else HOLD the last one — the GS part above
    // stays live through a late frame.
    static int16_t lastL = 0, lastR = 0;
    if (m_off < m_size) {
        lastL = buff_L[m_off];
        lastR = buff_R[m_off];
        ++m_off;
    } else if (m_size == 0) {
        lastL = lastR = 0;      // just set up, nothing played yet
    }
    const int32_t sL = dc_block((int32_t)lastL + gs_offL, s_dc_L);
    const int32_t sR = dc_block((int32_t)lastR + gs_offR, s_dc_R);
#if !PICO_RP2040  && defined(VGA_HDMI)
    if (is_hdmi_audio) {
        hdmi_audio_write_sample((int16_t)sL, (int16_t)sR);
        return;
    }
#endif
    if (Config::audio_driver == 3) {
/// TODO:
    }
    else if (is_i2s_enabled) {
        if (!pio_sm_is_tx_fifo_full(i2s_config.pio, i2s_config.sm)) {
            uint32_t w = ((uint32_t)(uint16_t)(int16_t)sR << 16) | (uint16_t)(int16_t)sL;
            pio_sm_put(i2s_config.pio, i2s_config.sm, w);
        }
    } else {
        // 8-bit PWM with first-order error feedback on each channel.
        static int16_t err_L = 0, err_R = 0;
        int32_t xL = sL + 0x8000 + err_L;
        if (xL < 0) xL = 0; else if (xL > 0xFFFF) xL = 0xFFFF;
        const uint16_t outL = (uint16_t)xL >> 8;
        err_L = (int16_t)(xL - ((int32_t)outL << 8));
        int32_t xR = sR + 0x8000 + err_R;
        if (xR < 0) xR = 0; else if (xR > 0xFFFF) xR = 0xFFFF;
        const uint16_t outR = (uint16_t)xR >> 8;
        err_R = (int16_t)(xR - ((int32_t)outR << 8));
        pwm_set_gpio_level(PWM_PIN0, outR);
        pwm_set_gpio_level(PWM_PIN1, outL);
    }
    return;
}

static bool __not_in_flash_func(timer_callback)(repeating_timer_t *rt) {
    pcm_call_inner();
    return true;
}

void pcm_call() {
    // Called from core1 busy-loop — now a no-op since audio is driven directly
    // from timer_callback interrupt. Kept for compatibility with render_core().
}

void pcm_cleanup(void) {
    cancel_repeating_timer(&m_timer);
    m_timer.delay_us = 0;
#if !PICO_RP2040
    if (is_hdmi_audio) {
        return;  // HDMI audio — no hardware to clean up
    }
#endif
    if (Config::audio_driver == 3) {
        // TODO:
    }
    else if (is_i2s_enabled) {
        i2s_volume(&i2s_config, 16);
        i2s_deinit(&i2s_config);
    } else {
        uint16_t o = 0;
        pwm_set_gpio_level(PWM_PIN0, o); // Право
        pwm_set_gpio_level(PWM_PIN1, o); // Лево
    ///    pwm_set_gpio_level(BEEPER_PIN, o); // Beeper
    }
}

/// size - bytes
void pcm_setup(int hz) {
    // Flush output buffer so pcm_call() outputs silence until new data arrives
    m_size = 0;
    m_off = 0;
    s_dc_L = s_dc_R = 0;
#if !PICO_RP2040
    if (is_hdmi_audio) {
        // HDMI audio — timer only, no I2S/PWM hardware
        if (m_timer.delay_us) cancel_repeating_timer(&m_timer);
        add_repeating_timer_us(-1000000 / hz, timer_callback, NULL, &m_timer);
        return;
    }
#endif
    if (Config::audio_driver == 3) {
        // TODO:
    }
    else if (is_i2s_enabled) {
        if (i2s_config.dma_buf) {
            pcm_cleanup();
        }
        i2s_config.sample_freq = hz;
        i2s_config.channel_count = 2;
        i2s_config.dma_trans_count = 1; // TODO: ensure
        i2s_init(&i2s_config);
    } else {
        if (m_timer.delay_us) {
            pcm_cleanup();
        }
    }
    //hz; // 44100;	//44000 //44100 //96000 //22050
    // negative timeout means exact delay (rather than delay between callbacks)
    add_repeating_timer_us(-1000000 / hz, timer_callback, NULL, &m_timer);
}
