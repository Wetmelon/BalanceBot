// What one control period costs on the C33: bot::Controller::tick timed with the DWT cycle counter,
// in a 16 KB task as main.cpp runs it (the OFMPC's QP needs more than the 4 KB main stack). Prints a
// line every few seconds; the board needs only USB.
//   pio run -e c33_bench -t upload          (c33_bench_clang: the same, compiled by clang)
//   PLATFORMIO_BUILD_FLAGS=-DBOT_PITCH_LAW=2 for the OFMPC, with its own PLATFORMIO_BUILD_DIR
// clang-format off
#include "balance_controller.hpp"
#include "board.hpp"
// clang-format on

static constinit bot::Controller controller;
static volatile float            sink;  // keeps the timed results alive
static volatile bool             healthy = true;
static volatile float            command = 0.0f;

// Out of line and fed from volatiles, as main.cpp's tick: inlined into run(), the bench's constant
// health and command would fold into the tick, and its work could move across the counter reads.
[[gnu::noinline]] static bot::Output timed_tick(const bot::Measurement& m) {
    return controller.tick(m, {.imu = healthy, .drives = healthy}, {.speed = command, .yaw_rate = command});
}

struct Stats {
    uint32_t min = UINT32_MAX, max = 0, iterations = 0;
    uint64_t sum = 0;
    uint32_t n   = 0;
    void     add(uint32_t c, uint32_t it) {
        min        = c < min ? c : min;
        max        = c > max ? c : max;
        iterations = it > iterations ? it : iterations;
        sum += c;
        ++n;
    }
};

// A wobble, so no tick sees the same input twice: lean within ±amp rad, wheels creeping.
static bot::Measurement wobble(uint32_t i, float amp) {
    const float u = static_cast<float>(static_cast<int32_t>((i * 2654435761U) >> 16) - 32768) / 32768.0f;  // [-1, 1)
    return {.pitch = amp * u, .pitch_rate = 10.0f * amp * u, .wheel_r = 1e-4f * static_cast<float>(i), .wheel_l = 1e-4f * static_cast<float>(i), .wheel_rate_r = 0.05f * u, .wheel_rate_l = -0.05f * u};
}

// Engage if it isn't, then time n balancing ticks at the given wobble; the stronger one pushes the
// lean limits.
static Stats run(float amp, uint32_t n) {
    static uint32_t i = 0;
    for (uint32_t k = 0; k < 1000 && controller.tick(wobble(i, 0.01f), {.imu = true, .drives = true}, {}).mode != bot::Mode::Active; ++k) {
        ++i;
    }
    Stats s;
    for (uint32_t k = 0; k < n; ++k, ++i) {
        const bot::Measurement m  = wobble(i, amp);
        const uint32_t         t0 = DWT->CYCCNT;
        const bot::Output      o  = timed_tick(m);
        s.add(DWT->CYCCNT - t0, controller.qp_iterations());
        sink = o.torque.left + o.torque.right;
        if (o.mode != bot::Mode::Active) {
            break;
        }
    }
    return s;
}

static void print(const char* what, const Stats& s) {
    const float us = static_cast<float>(SystemCoreClock) / 1e6f;
    Serial.print(what);
    Serial.print("\tn ");
    Serial.print(s.n);
    Serial.print("\tus min ");
    Serial.print(static_cast<float>(s.min) / us, 2);
    Serial.print(" mean ");
    Serial.print(static_cast<float>(s.sum / (s.n ? s.n : 1)) / us, 2);
    Serial.print(" max ");
    Serial.print(static_cast<float>(s.max) / us, 2);
    Serial.print("\tqp_it max ");
    Serial.println(s.iterations);
}

static void benchTask(void*) {
    for (;;) {
        Serial.print("law ");
        Serial.print(BOT_PITCH_LAW);
#if defined(__clang__)
        Serial.println(" clang " __clang_version__);
#else
        Serial.println(" gcc " __VERSION__);
#endif
        print("small wobble", run(0.01f, 5000));
        print("large wobble", run(0.2f, 2000));
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

void setup() {
    Serial.begin(115200);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    xTaskCreate(benchTask, "bench", 4096, nullptr, tskIDLE_PRIORITY + 1, nullptr);  // [words] as main.cpp's control task
    vTaskStartScheduler();
}

void loop() {}
