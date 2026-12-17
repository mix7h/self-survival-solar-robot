#define F_CPU 8000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <stdlib.h>
#include <stdint.h>

#define MOTOR_A_IS_RIGHT   1
#define LEFT_TRIM_PCT      100
#define RIGHT_TRIM_PCT     85
#define SERVO_HIGH_IS_LEFT 1
#define LDR_CH0_IS_LEFT    1
#define LDR_R_GAIN_PCT     110
#define LDR_DEADBAND_PCT   10

#define SUN_ON_TH          100
#define SUN_OFF_TH         75

#define PANEL_ENABLED      1
#define PANEL_LIMIT_DEG    45
#define STEPS_PER_REV      4096

#define CT_PERIOD_MS       2500
#define CT_MIN_GAIN16      48

#define TURN_90_MS         380

#define MOTOR_DDR   DDRD
#define MOTOR_PORT  PORTD
#define IN1 PD0
#define IN2 PD1
#define IN3 PD2
#define IN4 PD3
#define ENA PD4
#define ENB PD5
#define TRIG_PIN PD7
#define ECHO_PIN PD6

#define STEPPER_DDR  DDRB
#define STEPPER_PORT PORTB
#define SERVO_PIN    PB4

#define PWM_MAX        32
#define CRUISE_DUTY    32
#define PATROL_DUTY    32
#define SLOW_DUTY      26
#define TURN_DUTY      32
#define BACKUP_DUTY    32
#define MIN_STEER_DUTY 24
#define STEER_K        12

#define OBSTACLE_THRESHOLD_CM  34
#define EMERGENCY_CM           16
#define C_RANGE_CM             110
#define SLOW_ZONE_CM           90
#define BACKUP_IF_CM           20
#define COMMIT_STOP_CM         22

#define PEEK_MIN_CM            55
#define PEEK_MAX_CM            130
#define PEEK_ANG_HI            135
#define PEEK_ANG_LO            45
#define PEEK_COOLDOWN_MS       1200
#define PERIODIC_PEEK_MS       3500
#define PEEK_VALID_MS          2500
#define SIDE_RANGE_CM          90
#define SIDE_STOP_CM           28

#define BACKUP_MS         450
#define TRAP_WINDOW_MS    12000
#define STUCK_WINDOW_MS   1500
#define STUCK_DELTA_CM    3

#define BATTERY_FULL_V       8.2
#define BATTERY_RECHARGE_V   7.6
#define BATTERY_LOW_V        7.2
#define CHARGE_TIMEOUT_MS    4000
#define PATROL_DURATION_MS   15000UL

#define STEPPER_MAX_POS      ((int16_t)(((int32_t)STEPS_PER_REV * PANEL_LIMIT_DEG) / 360))
#define STEP_PERIOD_MS       6
#define DIST_MAX             300

volatile uint32_t g_ms = 0;
volatile uint8_t mA_dir = 0, mB_dir = 0, mA_duty = 0, mB_duty = 0;

ISR(TIMER2_COMP_vect) {
    static uint8_t ph = 0, sub = 0;
    if (++sub >= 16) { sub = 0; g_ms++; }
    ph = (ph + 1) & 31;
    uint8_t out = MOTOR_PORT & 0xF0;
    if (ph < mA_duty) { if (mA_dir == 1) out |= (1 << IN1); else if (mA_dir == 2) out |= (1 << IN2); }
    if (ph < mB_duty) { if (mB_dir == 1) out |= (1 << IN3); else if (mB_dir == 2) out |= (1 << IN4); }
    MOTOR_PORT = out;
}
static void init_timer2(void) {
    TCCR2 = (1 << WGM21) | (1 << CS21);
    OCR2  = 61;
    TIMSK |= (1 << OCIE2);
}
static uint32_t millis(void) {
    uint32_t m;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = g_ms; }
    return m;
}
static void wait_ms(uint32_t ms) { while (ms--) _delay_ms(1); }

static void motors(uint8_t dl, uint8_t dr, uint8_t ul, uint8_t ur) {
    uint16_t l = ((uint16_t)ul * LEFT_TRIM_PCT) / 100;
    uint16_t r = ((uint16_t)ur * RIGHT_TRIM_PCT) / 100;
    if (l > PWM_MAX) l = PWM_MAX;
    if (r > PWM_MAX) r = PWM_MAX;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
#if MOTOR_A_IS_RIGHT
        mA_dir = dr; mA_duty = (uint8_t)r;
        mB_dir = dl; mB_duty = (uint8_t)l;
#else
        mA_dir = dl; mA_duty = (uint8_t)l;
        mB_dir = dr; mB_duty = (uint8_t)r;
#endif
    }
}
static void stopRobot(void)                    { motors(0, 0, 0, 0); }
static void moveForward(uint8_t l, uint8_t r)  { motors(1, 1, l, r); }
static void moveBackward(uint8_t d)            { motors(2, 2, d, d); }
static void spinLeft(uint8_t d)                { motors(2, 1, d, d); }
static void spinRight(uint8_t d)               { motors(1, 2, d, d); }

volatile uint16_t servo_pulse_us = 1500;
static uint8_t  g_servo_cmd = 90;
static uint32_t g_settle_at = 0;

ISR(TIMER0_COMP_vect) {
    static uint16_t remaining = 0;
    static uint8_t  high = 0;
    if (remaining == 0) {
        uint16_t p = servo_pulse_us;
        if (high) { STEPPER_PORT &= ~(1 << SERVO_PIN); high = 0; remaining = 20000 - p; }
        else      { STEPPER_PORT |=  (1 << SERVO_PIN); high = 1; remaining = p; }
    }
    uint16_t slice = (remaining > 220) ? 200 : remaining;
    remaining -= slice;
    OCR0 = (uint8_t)(slice - 1);
}
static void init_servo(void) {
    TCCR0 = (1 << WGM01) | (1 << CS01);
    OCR0  = 99;
    TIMSK |= (1 << OCIE0);
}
static void servo_write(uint8_t angle) {
    int16_t delta = (int16_t)angle - (int16_t)g_servo_cmd;
    if (delta < 0) delta = -delta;
    uint16_t p = 600 + ((uint32_t)angle * 1800) / 180;
    g_servo_cmd = angle;
    if (delta > 0) g_settle_at = millis() + 50 + (uint32_t)delta * 2;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { servo_pulse_us = p; }
}

volatile uint16_t echo_start = 0;
volatile uint16_t echo_dur_us = 0;
volatile uint8_t  echo_waiting_fall = 0;
volatile uint8_t  echo_done = 0;

ISR(TIMER1_CAPT_vect) {
    uint16_t t = ICR1;
    if (!echo_waiting_fall) {
        echo_start = t;
        echo_waiting_fall = 1;
        TCCR1B &= ~(1 << ICES1);
    } else {
        echo_dur_us = (uint16_t)(t - echo_start);
        echo_done = 1;
        echo_waiting_fall = 0;
        TCCR1B |= (1 << ICES1);
    }
    TIFR = (1 << ICF1);
}
static void init_capture(void) {
    TCCR1A = 0;
    TCCR1B = (1 << CS11) | (1 << ICES1);
    TIMSK |= (1 << TICIE1);
}

#define PING_PERIOD_MS   44
#define ECHO_TIMEOUT_MS  26

static uint8_t  us_busy = 0;
static uint32_t us_t0 = 0;
static uint32_t us_reading_started = 0;
static uint8_t  us_reading_angle = 90;
static uint8_t  ping_angle = 90;
static int16_t  last_cm = DIST_MAX;
static uint8_t  g_us_new = 0;

static int16_t c_raw = DIST_MAX, c_ema = DIST_MAX;
static uint8_t c_hits = 0;

static int16_t imin(int16_t a, int16_t b) { return a < b ? a : b; }
static int16_t imax(int16_t a, int16_t b) { return a > b ? a : b; }
static int16_t clamp16(int16_t v, int16_t lo, int16_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void front_flush(void) { c_raw = c_ema = DIST_MAX; c_hits = 0; }

static void on_reading(int16_t cm, uint8_t ang) {
    last_cm = cm;
    if (ang != 90) return;
    c_raw = cm;
    c_ema = (c_ema + cm) / 2;
    if (cm < OBSTACLE_THRESHOLD_CM) { if (c_hits < 5) c_hits++; }
    else if (cm >= OBSTACLE_THRESHOLD_CM + 4) c_hits = 0;
}
static uint8_t blocked_now(void) { return c_hits >= 2; }

static void us_trigger(void) {
    MOTOR_PORT &= ~(1 << TRIG_PIN);
    _delay_us(2);
    MOTOR_PORT |= (1 << TRIG_PIN);
    _delay_us(10);
    MOTOR_PORT &= ~(1 << TRIG_PIN);
}
static void us_reset_capture(void) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        echo_waiting_fall = 0;
        echo_done = 0;
        TCCR1B |= (1 << ICES1);
        TIFR = (1 << ICF1);
    }
}
static uint8_t us_service(uint32_t now) {
    static uint32_t last_ping = 0;
    int16_t cm = -1;
    if (us_busy) {
        if (echo_done) {
            uint32_t c = echo_dur_us / 58;
            us_busy = 0;
            echo_done = 0;
            if (c < 2) c = 2;
            if (c > DIST_MAX) c = DIST_MAX;
            cm = (int16_t)c;
        } else if (now - us_t0 > ECHO_TIMEOUT_MS) {
            us_busy = 0;
            us_reset_capture();
            cm = DIST_MAX;
        }
        if (cm >= 0) {
            us_reading_started = us_t0;
            us_reading_angle = ping_angle;
            on_reading(cm, ping_angle);
            return 1;
        }
        return 0;
    }
    if (now >= g_settle_at && now - last_ping >= PING_PERIOD_MS) {
        us_reset_capture();
        ping_angle = g_servo_cmd;
        us_trigger();
        us_busy = 1;
        us_t0 = now;
        last_ping = now;
    }
    return 0;
}

static void init_ADC(void) {
    ADMUX = (1 << REFS0);
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1);
}
static uint16_t analogRead_AVR(uint8_t channel) {
    ADMUX = (1 << REFS0) | (channel & 0x07);
    _delay_us(50);
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));
    return ADC;
}
static float getBatteryVoltage(void) {
    uint16_t adcVal = analogRead_AVR(3);
    return ((adcVal * 5.0f) / 1023.0f) * 3.127f;
}

static int16_t filt_L = 512, filt_R = 512;
static float   g_batt = 8.0f;

static int16_t ldr_e = 0;
static uint8_t ldr_sat = 0;
static uint8_t ldr_bright = 0;
static int16_t ldr_raw_f = 0;
static int16_t br_off = 0;
#define BRIGHT_DIFF_TH  30
static int16_t g_gain = LDR_R_GAIN_PCT;
static int16_t sun_lvl16 = 0;
static uint8_t sun_strong = 0;

static uint16_t adc_sum8(uint8_t ch) {
    ADMUX = (1 << REFS0) | (ch & 0x07);
    _delay_us(50);
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));
    uint16_t sum = 0;
    for (uint8_t i = 0; i < 16; i++) {
        ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));
        sum += ADC;
    }
    return (sum + 1) / 2;
}
static int32_t conductance(uint16_t S) {
    uint32_t D = 8192u - S;
    return (int32_t)(((uint32_t)S * 1024u) / D);
}
static void ldr_update(void) {
    uint16_t sl = adc_sum8(0), sr = adc_sum8(1);
    filt_L = (int16_t)(sl / 8);
    filt_R = (int16_t)(sr / 8);
    uint16_t mx = (sl > sr) ? sl : sr;
    ldr_sat = (sl >= 8180 && sr >= 8180);
    ldr_bright = (mx > 8000) || (ldr_bright && mx > 7880);

    int32_t bl = conductance(sl);
    int32_t br = (conductance(sr) * g_gain) / 100;
    int32_t sum = bl + br;
    int16_t e = 0;
    if (sum > 30) e = (int16_t)(((bl - br) * 100) / sum);
    ldr_e = (int16_t)((ldr_e * 5 + e) / 6);

    int16_t avg = (int16_t)((filt_L + filt_R) / 2);
    sun_lvl16 = (int16_t)(sun_lvl16 + (((int32_t)avg * 16 - sun_lvl16) / 10));
    int16_t lvl = (int16_t)(sun_lvl16 / 16);
    if (!sun_strong && lvl >= SUN_ON_TH) sun_strong = 1;
    else if (sun_strong && lvl <= SUN_OFF_TH) sun_strong = 0;

    int16_t raw = (int16_t)(((int32_t)sl - (int32_t)sr) / 8);
    ldr_raw_f = (int16_t)((ldr_raw_f * 3 + raw) / 4);
}

static void sensors_slow_service(uint32_t now) {
    static uint32_t t_ldr = 0, t_bat = 0;
    if (now - t_ldr >= 80) { t_ldr = now; ldr_update(); }
    if (now - t_bat >= 100) { t_bat = now; g_batt = g_batt * 0.85f + getBatteryVoltage() * 0.15f; }
}

static int16_t step_pending = 0;
static int16_t step_pos = 0;
static int8_t  step_idx = 0;
static uint8_t step_energized = 0;
static uint32_t step_last = 0;

static void stepper_service(uint32_t now) {
    static const uint8_t seq[8] = {0x08, 0x0C, 0x04, 0x06, 0x02, 0x03, 0x01, 0x09};
    if (now - step_last < STEP_PERIOD_MS) return;
    if (step_pending == 0) {
        if (step_energized) {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { STEPPER_PORT &= 0xF0; }
            step_energized = 0;
        }
        return;
    }
    int8_t dir = (step_pending > 0) ? 1 : -1;
    if ((dir > 0 && step_pos >= STEPPER_MAX_POS) || (dir < 0 && step_pos <= -STEPPER_MAX_POS)) {
        step_pending = 0;
        return;
    }
    step_idx += dir;
    if (step_idx > 7) step_idx = 0;
    if (step_idx < 0) step_idx = 7;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        STEPPER_PORT = (STEPPER_PORT & 0xF0) | (seq[step_idx] & 0x0F);
    }
    step_energized = 1;
    step_pos += dir;
    step_pending -= dir;
    step_last = now;
}
#define PANEL_TRACK_SIGN  -1

static int8_t  pt_dir = 0;
static uint8_t pt_cnt = 0;
static int16_t pt_e0 = 0;
static uint8_t pt_mode = 0;
static uint32_t dim_since = 0;

static void panel_track(uint32_t now) {
    static uint32_t t = 0;
#if !PANEL_ENABLED
    (void)now;
    return;
#else
    if (step_pending != 0) return;
    if (now - t < 100) return;

    if (!sun_strong) {
        pt_dir = 0;
        if (dim_since == 0) dim_since = now;
        if ((now - dim_since) > 3000 && step_pos != 0) {
            int16_t n = clamp16(abs(step_pos), 1, 6);
            step_pending = (step_pos > 0) ? -n : n;
            t = now;
        }
        return;
    }
    dim_since = 0;

    uint8_t mode = ldr_bright ? 1 : 0;
    if (mode != pt_mode) { pt_mode = mode; pt_dir = 0; }

    if (ldr_sat) { pt_dir = 0; return; }

    int16_t e  = mode ? (int16_t)(ldr_raw_f - br_off) : ldr_e;
    int16_t db = mode ? BRIGHT_DIFF_TH : LDR_DEADBAND_PCT;
    int16_t ae = abs(e);
    if (ae <= db) { pt_dir = 0; return; }

    int8_t mv = ((e > 0) ? 1 : -1) * PANEL_TRACK_SIGN;
    if ((mv > 0 && step_pos >= STEPPER_MAX_POS) || (mv < 0 && step_pos <= -STEPPER_MAX_POS)) {
        pt_dir = 0;
        return;
    }

    int8_t d = (e > 0) ? 1 : -1;
    if (d != pt_dir) { pt_dir = d; pt_cnt = 0; pt_e0 = ae; }
    else if (++pt_cnt >= 15) {
        if (ae > pt_e0 - 10) {
            if (mode) {
                br_off = clamp16(br_off + clamp16(e, -30, 30), -80, 80);
            } else {
                int32_t ec = clamp16(e, -80, 80);
                int32_t ng = ((int32_t)g_gain * (100 + ec)) / (100 - ec);
                int32_t lo = ((int32_t)g_gain * 75) / 100, hi = ((int32_t)g_gain * 125) / 100;
                if (ng < lo) ng = lo;
                if (ng > hi) ng = hi;
                int32_t gmin = ((int32_t)LDR_R_GAIN_PCT * 75) / 100, gmax = ((int32_t)LDR_R_GAIN_PCT * 135) / 100;
                if (ng < gmin) ng = gmin;
                if (ng > gmax) ng = gmax;
                g_gain = (int16_t)ng;
            }
        }
        pt_cnt = 0;
        pt_e0 = ae;
    }

    int16_t n = mode ? clamp16(ae / 10, 1, 8) : clamp16(ae / 4, 1, 12);
    step_pending = (e > 0 ? n : -n) * PANEL_TRACK_SIGN;
    t = now;
#endif
}

typedef enum {
    STATE_SEARCH_SUN,
    STATE_ESCAPE_TRAP,
    STATE_CHARGE_SOLAR,
    STATE_PATROL_MISSION
} RobotState;

static RobotState currentState = STATE_SEARCH_SUN;
static uint32_t patrol_t0 = 0;
static uint32_t loss_t0 = 0;
static uint8_t  loss_active = 0;
static uint8_t  charged_full = 0;

#define EV_N 4
static uint32_t ev_t[EV_N];
static uint8_t  ev_i = 0;

static uint8_t ev_register(uint32_t now) {
    ev_t[ev_i] = now;
    ev_i = (ev_i + 1) % EV_N;
    uint8_t c = 0;
    for (uint8_t k = 0; k < EV_N; k++)
        if (ev_t[k] && (now - ev_t[k]) <= TRAP_WINDOW_MS) c++;
    return c;
}
static void ev_clear(void) {
    for (uint8_t k = 0; k < EV_N; k++) ev_t[k] = 0;
    ev_i = 0;
}

static uint8_t  pg_active = 0;
static uint32_t pg_t0 = 0;
static int16_t  pg_ref = 0;

static void progress_reset(void) { pg_active = 0; }
static uint8_t progress_check(uint32_t now) {
    if (!pg_active) { pg_active = 1; pg_t0 = now; pg_ref = c_ema; return 0; }
    if (now - pg_t0 < STUCK_WINDOW_MS) return 0;
    uint8_t stuck = (c_ema < 250 && abs(c_ema - pg_ref) < STUCK_DELTA_CM);
    pg_t0 = now;
    pg_ref = c_ema;
    return stuck;
}

static int16_t s_sm = 0;
static int8_t  lock_dir = 0;

typedef enum { PK_IDLE = 0, PK_HI, PK_LO, PK_RET } PkPhase;
static PkPhase  pk = PK_IDLE;
static uint32_t pk_last = 0, pk_time = 0;
static int16_t  pk_hi = DIST_MAX, pk_lo = DIST_MAX, pk_min = DIST_MAX + 1;
static uint8_t  pk_n = 0;

static uint8_t  tb_active = 0;
static uint32_t tb_end = 0, ct_t = 0;
static int16_t  ct_ref = 0;
static uint8_t  ct_init = 0;

static uint8_t speed_for_distance(int16_t d, uint8_t top) {
    if (d >= SLOW_ZONE_CM) return top;
    if (d <= OBSTACLE_THRESHOLD_CM) return SLOW_DUTY;
    return SLOW_DUTY + (uint16_t)(top - SLOW_DUTY) * (d - OBSTACLE_THRESHOLD_CM)
                       / (SLOW_ZONE_CM - OBSTACLE_THRESHOLD_CM);
}
static int16_t danger(int16_t d, int16_t range, int16_t stop) {
    if (d >= range) return 0;
    if (d <= stop) return 100;
    return (int16_t)(((int32_t)(range - d) * 100) / (range - stop));
}
static uint8_t peek_fresh(uint32_t now) { return (pk_time != 0) && ((now - pk_time) < PEEK_VALID_MS); }
static void peek_sides(uint32_t now, int16_t *openL, int16_t *openR) {
    *openL = DIST_MAX; *openR = DIST_MAX;
    if (!peek_fresh(now)) return;
#if SERVO_HIGH_IS_LEFT
    *openL = pk_hi; *openR = pk_lo;
#else
    *openL = pk_lo; *openR = pk_hi;
#endif
}

static int16_t goal_sun(uint8_t *has) {
    if (!sun_strong) { *has = 0; return 0; }
    int16_t p = step_pos * PANEL_TRACK_SIGN;
    if (abs(p) < 40) { *has = 0; return 0; }
    *has = 1;
    int16_t mag = clamp16(abs(p) / 4, 25, 80);
    uint8_t ch0_side = (p > 0);
    uint8_t left = LDR_CH0_IS_LEFT ? ch0_side : !ch0_side;
    return left ? -mag : mag;
}
static int16_t goal_explore(uint32_t now) {
    int16_t oL, oR;
    peek_sides(now, &oL, &oR);
    return clamp16((imin(oR, 150) - imin(oL, 150)) / 2, -40, 40);
}

static void drive_reactive(int16_t goal, uint8_t top, uint32_t now) {
    int16_t openL, openR;
    peek_sides(now, &openL, &openR);

    int16_t dC  = danger(c_ema, C_RANGE_CM, OBSTACLE_THRESHOLD_CM);
    int16_t dLf = danger(openL, SIDE_RANGE_CM, SIDE_STOP_CM);
    int16_t dRt = danger(openR, SIDE_RANGE_CM, SIDE_STOP_CM);

    int16_t s_av = dLf - dRt;
    if (dC > 15) {
        if (lock_dir == 0) lock_dir = (openR >= openL) ? 1 : -1;
        s_av += lock_dir * dC;
    } else if (dC < 8) {
        lock_dir = 0;
    }

    int16_t maxd = imax(dC, imax(dLf, dRt));
    int16_t s = clamp16((goal * (100 - maxd)) / 100 + s_av, -100, 100);
    if (g_us_new) s_sm = (s_sm * 2 + s) / 3;

    if (pk != PK_IDLE) top = SLOW_DUTY;
    int16_t eff = imin(c_ema, imin(openL, openR) + 25);
    int16_t v = speed_for_distance(eff, top);
    int16_t d = (s_sm * STEER_K) / 100;
    int16_t l = v + d, r = v - d;
    if (l > PWM_MAX) { r -= (l - PWM_MAX); l = PWM_MAX; }
    if (r > PWM_MAX) { l -= (r - PWM_MAX); r = PWM_MAX; }
    l = clamp16(l, MIN_STEER_DUTY, PWM_MAX);
    r = clamp16(r, MIN_STEER_DUTY, PWM_MAX);
    moveForward((uint8_t)l, (uint8_t)r);
}

static void peek_service(uint32_t now) {
    switch (pk) {
    case PK_IDLE: {
        uint8_t ahead = (c_raw < PEEK_MAX_CM) && (c_ema < PEEK_MAX_CM) && (c_ema > PEEK_MIN_CM);
        uint8_t periodic = (PERIODIC_PEEK_MS > 0) && ((now - pk_last) > PERIODIC_PEEK_MS);
        if (((now - pk_last) > PEEK_COOLDOWN_MS) && (ahead || periodic)) {
            pk_n = 0;
            pk_min = DIST_MAX + 1;
            servo_write(PEEK_ANG_HI);
            pk = PK_HI;
        }
        break;
    }
    case PK_HI:
        if (g_us_new && us_reading_angle == PEEK_ANG_HI) {
            if (last_cm < pk_min) pk_min = last_cm;
            if (++pk_n >= 2) {
                pk_hi = pk_min;
                pk_n = 0;
                pk_min = DIST_MAX + 1;
                servo_write(PEEK_ANG_LO);
                pk = PK_LO;
            }
        }
        break;
    case PK_LO:
        if (g_us_new && us_reading_angle == PEEK_ANG_LO) {
            if (last_cm < pk_min) pk_min = last_cm;
            if (++pk_n >= 2) {
                pk_lo = pk_min;
                servo_write(90);
                pk = PK_RET;
            }
        }
        break;
    case PK_RET:
        if (now >= g_settle_at) {
            pk = PK_IDLE;
            pk_last = now;
            pk_time = now;
            int16_t oL, oR;
            peek_sides(now, &oL, &oR);
            if (c_ema < C_RANGE_CM && abs(oR - oL) > 15) lock_dir = (oR > oL) ? 1 : -1;
        }
        break;
    }
}

typedef enum {
    AV_IDLE = 0, AV_BRAKE, AV_BACKUP, AV_SCAN, AV_TURN, AV_COMMIT
} AvPhase;

#define SCAN_N        4
#define SCAN_SAMPLES  2
static const uint8_t SCAN_ANG[SCAN_N] = {160, 125, 55, 20};

static AvPhase  av = AV_IDLE;
static uint32_t av_t0 = 0;
static uint8_t  av_i = 0, av_n = 0, av_level = 1, av_need_backup = 0;
static int16_t  av_cur_min = DIST_MAX + 1;
static int16_t  av_d[SCAN_N];
static int8_t   av_toward = 0;
static int8_t   last_toward = 0;
static int16_t  av_target = 60;
static uint16_t av_min_ms = 0, av_cap_ms = 0, av_commit_ms = 0;
static uint8_t  av_clear_cnt = 0;

static void spin_toward(int8_t toward_hi) {
    uint8_t left = ((toward_hi > 0) == (SERVO_HIGH_IS_LEFT != 0));
    if (left) spinLeft(TURN_DUTY); else spinRight(TURN_DUTY);
}

static void avoid_begin(uint8_t level, uint8_t backup, uint32_t now) {
    stopRobot();
    progress_reset();
    pk = PK_IDLE;
    tb_active = 0;
    servo_write(90);
    s_sm = 0;
    lock_dir = 0;
    av_level = level;
    av_need_backup = backup;
    av = AV_BRAKE;
    av_t0 = now;
}
static void av_start_scan(uint32_t now) {
    av_i = 0;
    av_n = 0;
    av_cur_min = DIST_MAX + 1;
    av_t0 = now;
    servo_write(SCAN_ANG[0]);
    av = AV_SCAN;
}
static void av_decide(uint32_t now) {
    servo_write(90);
    front_flush();

    int16_t hi_far = av_d[0], hi_near = av_d[1], lo_near = av_d[2], lo_far = av_d[3];
    int16_t far_need  = (av_level <= 1) ? 60 : (av_level == 2) ? 75 : 90;
    const int16_t near_need = 36;

    uint8_t hi_ok = (hi_far >= far_need) && (hi_near >= near_need);
    uint8_t lo_ok = (lo_far >= far_need) && (lo_near >= near_need);

    int16_t hi_sc = hi_far + hi_near, lo_sc = lo_far + lo_near;
    if (av_level >= 2) {
        if (last_toward > 0) hi_sc -= 30;
        else if (last_toward < 0) lo_sc -= 30;
    }

    uint16_t deg;
    if (hi_ok && !lo_ok)      av_toward = 1;
    else if (lo_ok && !hi_ok) av_toward = -1;
    else                      av_toward = (hi_sc >= lo_sc) ? 1 : -1;

    if (!hi_ok && !lo_ok) {
        deg = 170;
        av_target = 70;
    } else {
        deg = (av_level <= 1) ? 90 : (av_level == 2) ? 105 : 125;
        int16_t far = (av_toward > 0) ? hi_far : lo_far;
        av_target = clamp16((far * 2) / 3, 50, 100);
    }

    last_toward = av_toward;
    av_min_ms = (uint16_t)(((uint32_t)deg * TURN_90_MS) / 90);
    av_cap_ms = (uint16_t)(av_min_ms * 2u + 700u);
    av_commit_ms = (av_level <= 1) ? 500 : (av_level == 2) ? 900 : 1800;
    av_clear_cnt = 0;
    av_t0 = now;
    spin_toward(av_toward);
    av = AV_TURN;
}

static void avoid_service(uint32_t now) {
    switch (av) {
    case AV_BRAKE:
        if (now - av_t0 >= 150) {
            if (av_need_backup || c_raw < BACKUP_IF_CM) {
                moveBackward(BACKUP_DUTY);
                av = AV_BACKUP;
                av_t0 = now;
            } else {
                av_start_scan(now);
            }
        }
        break;

    case AV_BACKUP:
        if (now - av_t0 >= BACKUP_MS) {
            stopRobot();
            av_start_scan(now);
        }
        break;

    case AV_SCAN:
        if (g_us_new && us_reading_angle == SCAN_ANG[av_i]) {
            if (last_cm < av_cur_min) av_cur_min = last_cm;
            if (++av_n >= SCAN_SAMPLES) {
                av_d[av_i] = av_cur_min;
                av_i++;
                av_n = 0;
                av_cur_min = DIST_MAX + 1;
                if (av_i < SCAN_N) servo_write(SCAN_ANG[av_i]);
                else av_decide(now);
            }
        } else if (now - av_t0 > 4000) {
            for (uint8_t k = av_i; k < SCAN_N; k++) av_d[k] = 0;
            av_decide(now);
        }
        break;

    case AV_TURN: {
        uint32_t el = now - av_t0;
        if (g_us_new && us_reading_angle == 90 && us_reading_started >= av_t0 && el >= av_min_ms) {
            if (last_cm >= av_target) av_clear_cnt++; else av_clear_cnt = 0;
        }
        if (av_clear_cnt >= 2) {
            moveForward(CRUISE_DUTY, CRUISE_DUTY);
            av = AV_COMMIT;
            av_t0 = now;
        } else if (el > av_cap_ms) {
            stopRobot();
            av = AV_IDLE;
        }
        break;
    }

    case AV_COMMIT:
        if ((now - av_t0 >= av_commit_ms) || c_raw < COMMIT_STOP_CM) {
            stopRobot();
            av = AV_IDLE;
        }
        break;

    default:
        av = AV_IDLE;
        break;
    }
}

static uint8_t handle_obstacles(uint32_t now) {
    if (av != AV_IDLE) { avoid_service(now); return 1; }

    if (pk == PK_IDLE && c_raw < EMERGENCY_CM) {
        stopRobot();
        progress_reset();
        if (!blocked_now()) return 1;
    }

    if (pk == PK_IDLE && blocked_now()) {
        uint8_t lvl = ev_register(now);
        if (lvl >= 3) currentState = STATE_ESCAPE_TRAP;
        avoid_begin(lvl, 0, now);
        return 1;
    }

    if (pk == PK_IDLE && progress_check(now)) {
        uint8_t lvl = ev_register(now);
        if (lvl < 2) lvl = 2;
        if (lvl >= 3) currentState = STATE_ESCAPE_TRAP;
        avoid_begin(lvl, 1, now);
        return 1;
    }
    return 0;
}

static void search_light(uint32_t now) {
    if (tb_active) {
        if (now < tb_end) return;
        tb_active = 0;
        stopRobot();
        ct_t = now;
        ct_ref = sun_lvl16;
        s_sm = 0;
        return;
    }
    if (!ct_init) { ct_init = 1; ct_t = now; ct_ref = sun_lvl16; }
    if (now - ct_t >= CT_PERIOD_MS) {
        int16_t gain = (int16_t)(sun_lvl16 - ct_ref);
        ct_ref = sun_lvl16;
        ct_t = now;
        if (gain < CT_MIN_GAIN16) {
            uint16_t deg = 50 + (uint16_t)(now % 90);
            if ((now >> 4) & 1) spinLeft(TURN_DUTY); else spinRight(TURN_DUTY);
            tb_end = now + ((uint32_t)deg * TURN_90_MS) / 90;
            tb_active = 1;
            return;
        }
    }
    drive_reactive(goal_explore(now), CRUISE_DUTY, now);
}

static void run_search(uint32_t now) {
    if (handle_obstacles(now)) return;
    peek_service(now);
    if (pk != PK_IDLE) { drive_reactive(0, CRUISE_DUTY, now); return; }

    if (sun_strong && !charged_full) {
        if (abs(step_pos) < (int16_t)((STEPPER_MAX_POS * 7) / 10)) {
            stopRobot();
            progress_reset();
            servo_write(90);
            loss_active = 0;
            currentState = STATE_CHARGE_SOLAR;
            return;
        }
        uint8_t has_sun;
        int16_t goal = goal_sun(&has_sun);
        drive_reactive(goal, CRUISE_DUTY, now);
        return;
    }

    if (charged_full) {
        patrol_t0 = now;
        currentState = STATE_PATROL_MISSION;
        return;
    }

    search_light(now);
}

static void run_escape(uint32_t now) {
    if (av == AV_IDLE) {
        ev_clear();
        currentState = STATE_SEARCH_SUN;
    } else {
        avoid_service(now);
    }
}

static void run_charge(uint32_t now) {
    stopRobot();
    progress_reset();

    if (!sun_strong) {
        if (!loss_active) { loss_active = 1; loss_t0 = now; }
        else if (now - loss_t0 > CHARGE_TIMEOUT_MS) {
            loss_active = 0;
            currentState = STATE_SEARCH_SUN;
            return;
        }
    } else {
        loss_active = 0;
    }

    if (charged_full) {
        patrol_t0 = now;
        currentState = STATE_PATROL_MISSION;
    }
}

static void run_patrol(uint32_t now) {
    if (!handle_obstacles(now)) {
        peek_service(now);
        drive_reactive(goal_explore(now), PATROL_DUTY, now);
    }
    if (currentState == STATE_PATROL_MISSION &&
        ((now - patrol_t0) > PATROL_DURATION_MS || g_batt < BATTERY_LOW_V || (sun_strong && !charged_full))) {
        if (av == AV_IDLE) stopRobot();
        currentState = STATE_SEARCH_SUN;
    }
}

int main(void) {
    STEPPER_DDR |= 0x0F | (1 << SERVO_PIN);
    MOTOR_DDR |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << IN4) |
                 (1 << ENA) | (1 << ENB) | (1 << TRIG_PIN);
    MOTOR_DDR &= ~(1 << ECHO_PIN);
    MOTOR_PORT |= (1 << ENA) | (1 << ENB);

    init_ADC();
    init_capture();
    init_servo();
    init_timer2();
    sei();

    servo_write(90);
    stopRobot();

    filt_L = analogRead_AVR(0);
    filt_R = analogRead_AVR(1);
    g_batt = getBatteryVoltage();
    sun_lvl16 = (int16_t)(((filt_L + filt_R) / 2) * 16);
    charged_full = (g_batt >= BATTERY_FULL_V);
    wait_ms(500);

    while (1) {
        uint32_t now = millis();

        g_us_new = us_service(now);
        sensors_slow_service(now);
        stepper_service(now);
        panel_track(now);

        if (g_batt >= BATTERY_FULL_V) charged_full = 1;
        else if (g_batt < BATTERY_RECHARGE_V) charged_full = 0;

        switch (currentState) {
            case STATE_SEARCH_SUN:     run_search(now);  break;
            case STATE_ESCAPE_TRAP:    run_escape(now);  break;
            case STATE_CHARGE_SOLAR:   run_charge(now);  break;
            case STATE_PATROL_MISSION: run_patrol(now);  break;
        }
    }
}
