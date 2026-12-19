// ED-7275 / ATmega128. V7, one larger and faster square after a five-second countdown.
// PORF alone or with EXTRF can start the countdown, even after flashing.
// Any panel key cancels. External reset alone locks out motion.
// First test with the wheels clear of the surface. Keep power cutoff accessible.
// No obstacle or edge detection. Do not use on a tabletop or near people.
// Inferred map. No EEPROM or fuse writes in this program.
// Keep V4's conservative LCD and bus delays. This software value does
// not change the chip clock. Timer1 wall time is estimated separately.
#define F_CPU 16000000UL
#include <stdint.h>
#include <avr/io.h>
#include <util/delay.h>

#if !defined(__AVR_ATmega128__)
#error Build with -mmcu=atmega128
#endif
#define REG8(addr) (*(volatile uint8_t *)(uintptr_t)(addr))
#define LCD_PORT REG8(0x2000u)
#define LCD_CTL  REG8(0x2100u)
#define KEYS     REG8(0x2200u)
#define GATE     REG8(0x4A00u)
#define CTRL(n)  REG8(0x4000u+0x200u*(n))
#define DATA(n)  REG8(0x4100u+0x200u*(n))
// Three equivalent omni drives 120 degrees apart. Assume matching signs
// and distance per count, as suggested by the lab controller's mixer.
// Use two perpendicular zero-yaw translations, then their negatives.
// A = (round(sqrt(3)*K),-round(sqrt(3)*K),0), B = (K,K,-2K).
// The two shorter travels in B also get half the speed and acceleration.
// K sets size in wheel encoder units ONLY. No physical length is assumed.
// Reference V5: twice the velocity setting, ~1.70 times the area.
// K = round(512 * sqrt(1.70)). Encoder travel is rounded per axis.
// Keep the same acceleration, error threshold, and per-leg deadline.
#define K 668
#define MAX_VEL 4096u
#define ACCEL 80u
#if MAX_VEL > 4096u || MAX_VEL == 0u || (MAX_VEL % 2u)
#error Invalid velocity for this test
#endif
#if K < 96 || K > 668
#error K outside the bounded trial range
#endif
#define A_COUNT ((173205L*K+50000L)/100000L)
#define B_COUNT (2*K)
#define TOL 12
// In the V4 video, six displayed seconds took roughly 8.7 seconds.
// Estimated hardware clock is 11.0592 MHz (unconfirmed). At /1024,
// 10800 timer ticks are about one real second on this robot.
#define TIMER_HZ (11059200UL/1024UL)
#define COUNTDOWN_SEC 5u
#if COUNTDOWN_SEC < 1 || COUNTDOWN_SEC*TIMER_HZ > 65535UL
#error Countdown must fit in one Timer1 cycle
#endif
#define TIME_LIMIT_MS 16000UL
#define MAX_TICKS (TIMER_HZ*TIME_LIMIT_MS/1000UL)
#define SAMPLE_TICKS (TIMER_HZ/2UL)
// Half the V5 dwell, with the same delay calibration. Only after a
// verified stop with drive inhibited. The key check runs throughout.
#define CORNER_MS 500
#define AXES 3
static const int16_t path[4][AXES]={
    { A_COUNT,-A_COUNT,       0},
    { K,       K,      -B_COUNT},
    {-A_COUNT, A_COUNT,       0},
    {-K,      -K,       B_COUNT}
};
static uint8_t side;
static int32_t prev[AXES];
#if defined(MCUCSR)
#define RESET_FLAGS MCUCSR
#else
#define RESET_FLAGS MCUSR
#endif

static uint8_t phase, axis, status_byte, monitoring, running;

static uint16_t last_timer;
static uint32_t motion_ticks;

static void inhibit(void) {
    GATE=0xF8;
    PORTE |= 0x40;
    DDRE |= 0x40;
    TCCR1B=0;
    running=0;
    // Keep key monitoring active between sides.
}

static void end_test(const char *message) __attribute__((noreturn));
static void check_stop(void) {
    if (monitoring && KEYS!=0xFF) end_test("KEY STOP");
    if (running) {
        // Timer1 wraps after about 6 s at the estimated clock. Sample every
        // few ms while running. Unsigned 16-bit differences handle the wrap.
        uint16_t now=TCNT1;
        motion_ticks+=(uint16_t)(now-last_timer);
        last_timer=now;
        if (motion_ticks>=MAX_TICKS) end_test("TIME LIMIT");
    }
}

static void lcd(uint8_t rs, uint8_t value) {
    check_stop();
    LCD_CTL=rs;
    LCD_PORT=value;
    _delay_us(5);
    LCD_CTL=rs|4;
    _delay_us(5);
    LCD_CTL=rs;
    _delay_ms(2);
}
static void text_at(uint8_t addr, const char *s) {
    lcd(0,addr);
    while (*s) lcd(1,(uint8_t)*s++);
}
static void show_hex(uint8_t n) {
    const char *h="0123456789ABCDEF";
    lcd(1,h[n>>4]); lcd(1,h[n&15]);
}
static void screen_init(void) {
    LCD_CTL=0;
    _delay_ms(100);
    for (uint8_t i=0;i<3;i++) {lcd(0,0x30);_delay_ms(5);}
    lcd(0,0x38); lcd(0,0x0C); lcd(0,1); lcd(0,6);
}
static void end_test(const char *message) {
    // Cut the board output before displaying anything. Never retry on a fault.
    inhibit();
    monitoring=0;
    lcd(0,1);
    text_at(0x80,message);
    if (phase==0) {
        text_at(0xC0,"BOOT S="); show_hex(status_byte);
    } else {
        text_at(0xC0,"L"); lcd(1,'1'+side);
        text_at(0xC3,"M"); lcd(1,'0'+axis);
        text_at(0xC6,"P"); show_hex(phase);
        text_at(0xCA,"S="); show_hex(status_byte);
    }
    for (;;) {}
}
static void wait_checked(uint16_t ms) {
    while (ms--) {check_stop(); _delay_ms(1);}
    check_stop();
}

// LM628/629-style byte pairs, high byte first. Idle wait has an upper limit.
static uint8_t ready(uint8_t i) {
    axis=i;
    for (uint16_t n=0;n<400;n++) {
        check_stop();
        _delay_us(5);
        status_byte=CTRL(i);
        if (status_byte&1) continue;
        if (status_byte&0x20) end_test("POSITION ERROR");
        if (status_byte&2) end_test("COMMAND ERROR");
        return status_byte;
    }
    end_test("BUSY TIMEOUT");
}
static void command(uint8_t i,uint8_t op) {
    ready(i);
    CTRL(i)=op;
}
static void send_word(uint8_t i,uint16_t v) {
    ready(i);
    DATA(i)=(uint8_t)(v>>8);
    DATA(i)=(uint8_t)v;
}
static void send_long(uint8_t i,uint32_t v) {
    send_word(i,(uint16_t)(v>>16));
    send_word(i,(uint16_t)v);
}
static void prepare(uint8_t i,int32_t target) {
    phase=2;
    command(i,0x1D); send_word(i,0);             // clear interrupt flags
    command(i,0x1E); send_word(i,0x000E);        // filter from original program
    send_word(i,2000); send_word(i,2); send_word(i,500);
    command(i,0x04);
    wait_checked(2);
    phase=3;
    command(i,0x1A); send_word(i,TOL);           // tracking error shutdown
    command(i,0x1F); send_word(i,0x002B);       // finite relative position
    const uint8_t half=(side&1u) && i<2;
    send_long(i,half ? ACCEL/2u : ACCEL);
    send_long(i,half ? MAX_VEL/2u : MAX_VEL);
    send_long(i,(uint32_t)target);
    uint8_t s=ready(i);
    if (!(s&0x80)) end_test("AXIS ACTIVE");
    if (s&4) end_test("FLAG NOT CLEARED");
}
static int32_t read_position(uint8_t i) {
    command(i,0x0A);
    uint32_t raw=0;
    for (uint8_t k=0;k<2;k++) {
        ready(i);
        raw=(raw<<8)|DATA(i);
        _delay_us(3);
        raw=(raw<<8)|DATA(i);
    }
    return (int32_t)raw;
}
// Poll all three axes, including the unpowered wheel on legs 1 and 3.
// Do not proceed to another side after a fault or a missed target.
static void check_positions(uint8_t final) {
    for (uint8_t i=0;i<AXES;i++) {
        const int32_t goal=path[side][i];
        const int32_t distance=goal<0 ? -goal : goal;
        int32_t raw=read_position(i);
        if (raw < -(distance+TOL) || raw > distance+TOL)
            end_test(goal ? "OUT OF RANGE" : "IDLE WHEEL MOVED");
        if (!goal) continue;
        int32_t pos=(goal<0) ? -raw : raw;
        if (pos < -TOL || pos < prev[i]-TOL) end_test("WRONG DIRECTION");
        if (pos < distance-TOL) {
            if (final) end_test("CHECK ENCODERS");
            if (pos < prev[i]+4) end_test("NO PROGRESS");
        }
        prev[i]=pos;
    }
}

static void stop_and_verify(void) {
    phase=6;
    for (uint8_t i=0;i<AXES;i++) {
        if (!path[side][i]) continue;
        command(i,0x1F); send_word(i,0x0100); command(i,0x01);
    }
    wait_checked(2);
    for (uint8_t i=0;i<AXES;i++)
        if (!(ready(i)&0x80)) end_test("CHECK STOP");
    GATE=0xF8;
    phase=7;
    check_positions(1);
    inhibit();
}

static void run_side(void) {
    phase=1;
    check_stop();
    lcd(0,1);
    text_at(0x80,"V7 SIDE "); lcd(1,'1'+side); lcd(1,'/'); lcd(1,'4');
    text_at(0xC0,"ANY KEY = STOP");
    // PE6 was held high with drive inhibited during countdown or corner.
    // Restart controllers every side to repeat the V2/V3 relative move.
    PORTE &= (uint8_t)~0x40;
    wait_checked(10);
    for (uint8_t i=0;i<AXES;i++) {
        prev[i]=0;
        if ((ready(i)&0xBF)!=0x84) end_test("BAD RESET STATUS");
        int32_t zero=read_position(i);
        if (zero < -2 || zero > 2) end_test("CHECK ZERO");
    }
    for (uint8_t i=0;i<AXES;i++)
        if (path[side][i]) prepare(i,path[side][i]);
    phase=4;
    for (uint8_t i=0;i<AXES;i++)
        if (!(ready(i)&0x80)) end_test("AXIS ACTIVE");
    check_stop();
    TCCR1A=0; TCCR1B=0; TCNT1=0;
    last_timer=0;
    motion_ticks=0;
    uint32_t next_sample=SAMPLE_TICKS;
    TCCR1B=(1<<CS12)|(1<<CS10);
    running=1;
    GATE=0x07;
    for (uint8_t i=0;i<AXES;i++)
        if (path[side][i]) command(i,1);
    phase=5;
    for (uint16_t polls=0;polls<TIME_LIMIT_MS;polls++) {
        wait_checked(1);
        uint8_t all_done=1;
        for (uint8_t i=0;i<AXES;i++) {
            uint8_t s=ready(i);
            if (!path[side][i]) {
                if (!(s&0x80)) end_test("AXIS ACTIVE");
                continue;
            }
            if (s&0x80) end_test("MOTOR OFF");
            if (!(s&4)) all_done=0;
        }
        if (all_done) {
            stop_and_verify();
            return;
        }
        if (motion_ticks>=next_sample) {
            check_positions(0);
            next_sample+=SAMPLE_TICKS;
        }
    }
    end_test("TIME LIMIT");
}

int main(void) {
    const uint8_t reason=RESET_FLAGS&0x1F;
    RESET_FLAGS=0;
    MCUCR=0x80; XMCRA=0x44; XMCRB=0x80;
    inhibit();
    uint8_t held_at_boot=(KEYS!=0xFF);
    screen_init();
    status_byte=reason;
    // Accept the observed power-on + external reset combination.
    // Block external-only, unknown, watchdog, brown-out and JTAG resets.
    if (reason!=0x01 && reason!=0x03) end_test("V7 RESET LOCK");
    if (held_at_boot) end_test("KEY STOP");
    monitoring=1;
    check_stop();
    text_at(0x80,"V7 SQUARE IN ");
    text_at(0xC0,"ANY KEY = STOP");
    // Time the digits together, including LCD writes. Keep output
    // inhibited until run_side has checked every controller.
    TCCR1A=0; TCCR1B=0; TCNT1=0;
    TCCR1B=(1<<CS12)|(1<<CS10);
    uint16_t deadline=0;
    for (uint8_t sec=COUNTDOWN_SEC;sec>0;--sec) {
        deadline+=(uint16_t)TIMER_HZ;
        lcd(0,0x8D);
        lcd(1,'0'+sec/10);
        lcd(1,'0'+sec%10);
        while (TCNT1<deadline) {
            check_stop();
            _delay_ms(1);
        }
        check_stop();
    }
    TCCR1B=0;
    for (side=0;side<4;side++) {
        run_side();
        if (side<3) {
            phase=8;
            text_at(0x80,"CORNER PAUSE");
            wait_checked(CORNER_MS);
        }
    }
    inhibit();
    monitoring=0;
    lcd(0,1);
    text_at(0x80,"SQUARE DONE");
    text_at(0xC0,"4/4 MOTORS OFF");
    for (;;) {}
}
