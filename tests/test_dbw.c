#include "service.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void check(bool condition, unsigned line, const char *expression)
{
    if (!condition) {
        fprintf(stderr, "%s:%u: %s\n", __FILE__, line, expression);
        exit(EXIT_FAILURE);
    }
}

#define CHECK(condition) check((condition), __LINE__, #condition)

typedef struct {
    Dbw dbw;
    DbwInputs in;
    uint32_t now;
} Fixture;

static DbwConfig config(void)
{
    DbwConfig cfg;
    dbw_defaults(&cfg);
    cfg.sensor[0] = (DbwTrack){600, 3500};
    cfg.sensor[1] = (DbwTrack){3300, 900};
    cfg.sensor[2] = (DbwTrack){450, 3650};
    cfg.sensor[3] = (DbwTrack){3600, 700};
    cfg.current_limit = 3100;
    return cfg;
}

static void position(Fixture *f, unsigned first, int value)
{
    for (unsigned i = first; i < first + 2; ++i) {
        DbwTrack track = f->dbw.cfg.sensor[i];
        f->in.raw[i] = (uint16_t)(track.zero + ((int)track.full - track.zero) * value / 1000);
    }
}

static void tick(Fixture *f, unsigned ms)
{
    while (ms-- != 0) {
        dbw_tick(&f->dbw, &f->in, ++f->now);
    }
}

static Fixture fixture(uint8_t mode)
{
    Fixture f = {
        .dbw.motor_image = true,
        .in = {.adc_ok = true, .permit = true, .brake_released = true,
               .current = 370, .reference = {2820, 2820}},
    };
    DbwConfig cfg = config();
    cfg.mode = mode;
    dbw_install(&f.dbw, &cfg, DBW_CAL_APP | DBW_CAL_TPS);
    position(&f, 0, 0);
    position(&f, 2, 90);
    tick(&f, 110);
    return f;
}

static void frame(uint8_t bytes[8], uint8_t counter, bool enable, uint16_t target)
{
    memset(bytes, 0, 8);
    bytes[0] = 1;
    bytes[1] = counter;
    bytes[2] = enable ? 1 : 0;
    dbw_put16(bytes + 4, target);
    bytes[7] = dbw_can_crc(DBW_CAN_CMD, bytes);
}

static void arm(Fixture *f)
{
    f->in.run = true;
    tick(f, 1);
    CHECK(f->dbw.state == DBW_RUN && f->dbw.powered);
}

static void test_config(void)
{
    DbwConfig cfg, decoded;
    dbw_defaults(&cfg);
    CHECK(!dbw_config_valid(&cfg));
    cfg = config();
    CHECK(dbw_config_valid(&cfg));
    uint8_t a[DBW_PAGE_BYTES], b[DBW_PAGE_BYTES];
    dbw_pack_config(&cfg, a);
    dbw_unpack_config(&decoded, a);
    dbw_pack_config(&decoded, b);
    CHECK(memcmp(a, b, sizeof a) == 0);
    CHECK(dbw_get16(a + 34) == 1024 && a[46] == 0);
    CHECK(dbw_curve(&cfg, 0) == 0 && dbw_curve(&cfg, 125) == 45);
    CHECK(dbw_curve(&cfg, 187) == 67 && dbw_curve(&cfg, 1000) == 850);
    CHECK(dbw_crc32((const uint8_t *)"123456789", 9) == UINT32_C(0xcbf43926));
    uint16_t previous = 0;
    for (unsigned i = 0; i <= 1000; ++i) {
        uint16_t actual = dbw_curve(&cfg, (uint16_t)i);
        CHECK(actual >= previous && actual <= cfg.target_limit);
        previous = actual;
    }
    decoded.curve[5] = 950;
    CHECK(!dbw_config_valid(&decoded));
    decoded = cfg;
    decoded.sensor[3].full = decoded.sensor[3].zero;
    CHECK(!dbw_config_valid(&decoded));
}

static void test_arming(void)
{
    Fixture f = fixture(0);
    f.dbw.motor_image = false;
    f.in.run = true;
    tick(&f, 1);
    CHECK(f.dbw.state == DBW_OFF);
    f.dbw.motor_image = true;
    tick(&f, 5);
    CHECK(f.dbw.state == DBW_OFF);
    f.in.run = false;
    tick(&f, 1);
    position(&f, 0, 700);
    f.in.run = true;
    tick(&f, 1);
    CHECK(f.dbw.state == DBW_OFF);
    position(&f, 0, 0);
    tick(&f, 100);
    CHECK(f.dbw.state == DBW_OFF);
    f.in.run = false;
    tick(&f, 1);
    f.in.raw[1] -= 120; /* Track 2 at 5%, track 1 at 0%. */
    f.in.run = true;
    tick(&f, 1);
    CHECK(f.dbw.state == DBW_OFF && !f.dbw.powered);
    position(&f, 0, 0);
    f.in.run = false;
    tick(&f, 1);
    f.dbw.dirty = true;
    f.in.run = true;
    tick(&f, 1);
    CHECK(f.dbw.state == DBW_OFF);
    f.dbw.dirty = false;
    f.in.run = false;
    tick(&f, 1);
    position(&f, 2, 180);
    f.in.run = true;
    tick(&f, 1);
    CHECK(f.dbw.state == DBW_OFF && !f.dbw.powered);
    f.in.run = false;
    position(&f, 2, 90);
    tick(&f, 1);
    arm(&f);
    f.in.run = false;
    f.in.permit = false;
    tick(&f, 1);
    CHECK(f.dbw.state == DBW_OFF && !f.dbw.powered && f.dbw.fault == 0);
}

static void test_faults(void)
{
    const uint32_t expected[] = {DBW_F_ADC, DBW_F_APP_RANGE, DBW_F_APP_PAIR, DBW_F_TPS_RANGE,
        DBW_F_TPS_PAIR, DBW_F_REF, DBW_F_CURRENT, DBW_F_DRIVER, DBW_F_PERMIT, DBW_F_PERMIT};
    for (unsigned i = 0; i < sizeof expected / sizeof expected[0]; ++i) {
        Fixture f = fixture(0);
        arm(&f);
        switch (i) {
        case 0: f.in.adc_ok = false; break;
        case 1: f.in.raw[0] = 0; break;
        case 2: f.in.raw[0] = 2000; break;
        case 3: f.in.raw[2] = 4095; break;
        case 4: f.in.raw[3] = 2100; break;
        case 5: f.in.reference[1] = 2400; break;
        case 6: f.in.current = 3300; break;
        case 7: f.in.bridge_fault = true; break;
        case 8: f.in.brake_released = false; break;
        case 9: f.in.permit = false; break;
        default: CHECK(false);
        }
        tick(&f, 1);
        CHECK(f.dbw.state == DBW_FAULT);
        CHECK(!f.dbw.powered && f.dbw.duty == 0 && (f.dbw.fault & expected[i]));
        f.in = fixture(0).in;
        tick(&f, 200);
        CHECK(f.dbw.state == DBW_FAULT && !f.dbw.powered);
    }
}

static double model(Fixture *f, double pos)
{
    tick(f, 1);
    const double spring_at = 90.0;
    double duty = f->dbw.powered ? f->dbw.duty : 0;
    pos += (duty * 0.08 + (spring_at - pos) * 0.013);
    if (pos < 0) {
        pos = 0;
    } else if (pos > 1000) {
        pos = 1000;
    }
    position(f, 2, (int)pos);
    return pos;
}

static void test_loop_and_jam(void)
{
    Fixture f = fixture(0);
    arm(&f);
    double plant = 90;
    position(&f, 0, 780);
    for (unsigned i = 0; i < 1400; ++i) {
        plant = model(&f, plant);
        CHECK(f.dbw.state == DBW_RUN && abs(f.dbw.duty) <= f.dbw.cfg.duty_limit);
    }
    CHECK(abs((int)f.dbw.target - f.dbw.throttle) <= 20);
    CHECK(f.dbw.throttle > 500 && f.dbw.throttle < 650);
    position(&f, 0, 0);
    for (unsigned i = 0; i < 600; ++i) {
        plant = model(&f, plant);
        CHECK(f.dbw.duty <= 0);
    }
    CHECK(f.dbw.state == DBW_RUN && f.dbw.throttle < 30);
    position(&f, 0, 950);
    tick(&f, 500);
    CHECK(f.dbw.state == DBW_FAULT && (f.dbw.fault & DBW_F_TRACK));
}

static void test_can(void)
{
    uint8_t bytes[8];
    const uint8_t vector[7] = {1, 254, 1, 0, 0, 0, 0};
    CHECK(dbw_can_crc(DBW_CAN_CMD, vector) == 0x68);
    Fixture f = fixture(1);
    frame(bytes, 254, true, 0);
    CHECK(dbw_can_command(&f.dbw.can, bytes, f.now));
    tick(&f, 10);
    frame(bytes, 255, true, 0);
    CHECK(dbw_can_command(&f.dbw.can, bytes, f.now));
    tick(&f, 10);
    frame(bytes, 0, true, 0);
    CHECK(dbw_can_command(&f.dbw.can, bytes, f.now));
    arm(&f);
    tick(&f, 9);
    frame(bytes, 1, true, 900);
    CHECK(dbw_can_command(&f.dbw.can, bytes, f.now));
    tick(&f, 8);
    CHECK(f.dbw.target == 0);
    position(&f, 0, 250);
    tick(&f, 30);
    CHECK(f.dbw.target <= dbw_curve(&f.dbw.cfg, f.dbw.pedal));
    tick(&f, 22);
    CHECK(f.dbw.state == DBW_FAULT && f.dbw.fault == DBW_F_CAN);
    DbwCan boundary = {0};
    CHECK(dbw_can_command(&boundary, bytes, UINT32_MAX - 8u));
    CHECK(!dbw_can_command(&boundary, bytes, 8));
    frame(bytes, 20, true, 500);
    CHECK(dbw_can_command(&boundary, bytes, 9));
    frame(bytes, 21, true, 500);
    CHECK(!dbw_can_command(&boundary, bytes, 9));
    CHECK(dbw_can_command(&boundary, bytes, 10));
    bytes[5] ^= 1u;
    CHECK(!dbw_can_command(&boundary, bytes, 20));
    frame(bytes, 31, true, 200);
    CHECK(dbw_can_command(&boundary, bytes, UINT32_MAX - 30u));
    frame(bytes, 32, true, 200);
    CHECK(dbw_can_command(&boundary, bytes, UINT32_MAX - 10u));
    frame(bytes, 33, true, 200);
    CHECK(dbw_can_command(&boundary, bytes, 8));
    CHECK(dbw_can_ready(&boundary, 67));
    CHECK(!dbw_can_ready(&boundary, 68));
    uint8_t state[8], diag[8];
    dbw_can_feedback(&f.dbw, 15, state, diag);
    CHECK(state[2] == DBW_FAULT && state[7] == dbw_can_crc(DBW_CAN_STATE, state));
    CHECK(dbw_get32(diag + 2) == DBW_F_CAN && diag[7] == dbw_can_crc(DBW_CAN_DIAG, diag));
}

static void test_calibration(void)
{
    Fixture f = fixture(0);
    f.in.bench = true;
    CHECK(dbw_start_calibration(&f.dbw, &f.in));
    int pos = 90;
    for (unsigned i = 0; i < 800 && !f.dbw.cal_result; ++i) {
        tick(&f, 1);
        CHECK(f.dbw.state != DBW_FAULT);
        pos += f.dbw.duty > 0 ? 5 : (f.dbw.duty < 0 ? -5 : 0);
        pos = pos < 0 ? 0 : (pos > 1000 ? 1000 : pos);
        position(&f, 2, pos);
    }
    CHECK(f.dbw.cal_result && f.dbw.dirty && !f.dbw.powered);
    CHECK(f.dbw.calibrated.sensor[2].zero == 450 && f.dbw.calibrated.sensor[3].full == 700);
    f = fixture(0);
    f.in.bench = true;
    CHECK(dbw_start_calibration(&f.dbw, &f.in));
    tick(&f, 1401);
    CHECK(f.dbw.state == DBW_FAULT && f.dbw.fault == DBW_F_CAL);
    f = fixture(0);
    f.in.bench = true;
    CHECK(dbw_start_calibration(&f.dbw, &f.in));
    position(&f, 2, 170);
    tick(&f, 1);
    CHECK(f.dbw.state == DBW_FAULT && f.dbw.fault == DBW_F_CAL);
    f = fixture(0);
    f.in.bench = true;
    CHECK(dbw_start_calibration(&f.dbw, &f.in));
    f.in.bench = false;
    tick(&f, 1);
    CHECK(f.dbw.state == DBW_FAULT && f.dbw.fault == DBW_F_CAL);
}

typedef struct { uint8_t data[256]; size_t quota; bool fail_read; } FakeFram;

static bool read_fake(void *context, uint16_t address, uint8_t *data, size_t n)
{
    FakeFram *fram = context;
    CHECK(n + address <= sizeof fram->data);
    if (fram->fail_read) {
        return false;
    }
    memcpy(data, fram->data + address, n);
    return true;
}

static bool write_fake(void *context, uint16_t address, const uint8_t *data, size_t n)
{
    FakeFram *fram = context;
    CHECK(n + address <= sizeof fram->data);
    size_t written = n <= fram->quota ? n : fram->quota;
    memcpy(fram->data + address, data, written);
    fram->quota -= written;
    return written == n;
}

static DbwStore fake_store(FakeFram *fram)
{
    return (DbwStore){.read = read_fake, .write = write_fake, .context = fram};
}

static void test_storage(void)
{
    FakeFram fram = {.quota = SIZE_MAX};
    DbwStore store = fake_store(&fram);
    DbwConfig cfg = config(), recovered;
    uint8_t flags;
    CHECK(dbw_load(&store, &recovered, &flags) == DBW_STORE_EMPTY);
    CHECK(dbw_save(&store, &cfg, 3));
    CHECK(dbw_save(&store, &cfg, 3));
    FakeFram before = fram;
    cfg.ki += 1;
    for (size_t cut = 0; cut <= 72; ++cut) {
        fram = before;
        fram.quota = cut;
        CHECK(dbw_load(&store, &recovered, &flags) == DBW_STORE_VALID && flags == 3);
        CHECK(dbw_save(&store, &cfg, 1) == (cut == 72));
        DbwStore reboot = fake_store(&fram);
        CHECK(dbw_load(&reboot, &recovered, &flags) == DBW_STORE_VALID);
        CHECK(recovered.ki == (cut == 72 ? cfg.ki : cfg.ki - 1));
        CHECK(flags == (cut == 72 ? 1 : 3));
    }
    fram.data[17] ^= 0x20u;
    CHECK(dbw_load(&store, &recovered, &flags) == DBW_STORE_VALID && flags == 3);
    fram.data[128 + 17] ^= 0x20u;
    CHECK(dbw_load(&store, &recovered, &flags) == DBW_STORE_ERROR);
    fram = before;
    fram.fail_read = true;
    CHECK(dbw_load(&store, &recovered, &flags) == DBW_STORE_ERROR);
}

static size_t serial_packet(DbwService *s, Fixture *f, DbwStore *store,
                            const uint8_t *payload, uint8_t n, bool corrupt, uint8_t *out)
{
    uint8_t bytes[DBW_SERIAL_FRAME];
    bytes[0] = 0;
    bytes[1] = n;
    memcpy(bytes + 2, payload, n);
    uint32_t crc = dbw_crc32(payload, n);
    for (unsigned i = 0; i < 4; ++i) {
        bytes[n + 2u + i] = (uint8_t)(crc >> (24u - 8u * i));
    }
    if (corrupt) {
        bytes[n + 5u] ^= 1u;
    }
    size_t reply = 0;
    for (unsigned i = 0; i < n + 6u; ++i) {
        reply = dbw_service_byte(s, &f->dbw, &f->in, store, f->now, bytes[i], out);
        CHECK(i == n + 5u || reply == 0);
    }
    CHECK(reply == (size_t)out[1] + 6u && out[0] == 0);
    uint32_t expected = dbw_crc32(out + 2, out[1]);
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(out[out[1] + 2u + i] == (uint8_t)(expected >> (24u - 8u * i)));
    }
    return reply;
}

static void test_serial(void)
{
    Fixture f = fixture(0);
    FakeFram fram = {.quota = SIZE_MAX};
    DbwStore store = fake_store(&fram);
    DbwService s = {0};
    uint8_t out[DBW_SERIAL_FRAME];
    dbw_service_sync(&s, &f.dbw);
    CHECK(dbw_service_byte(&s, &f.dbw, &f.in, &store, 0, 'Q', out) == 18);
    CHECK(serial_packet(&s, &f, &store, (const uint8_t *)"Q", 1, false, out) == 25);
    CHECK(memcmp(out + 3, "DBW F446 Bench 001", 18) == 0);
    CHECK(serial_packet(&s, &f, &store, (const uint8_t *)"A", 1, false, out) == DBW_LIVE_BYTES + 7);
    CHECK(dbw_get16(out + 3 + 4) == 600);
    const uint8_t read[] = {'r', 0, 1, 0, 0, DBW_PAGE_BYTES, 0};
    const uint8_t edit[] = {'w', 0, 1, 36, 0, 1, 0, 60};
    const uint8_t range[] = {'w', 0, 1, 48, 0, 1, 0, 60};
    const uint8_t burn[] = {'b', 0, 1};
    CHECK(serial_packet(&s, &f, &store, read, sizeof read, false, out) == DBW_PAGE_BYTES + 7);
    serial_packet(&s, &f, &store, edit, sizeof edit, true, out);
    CHECK(out[2] == 0x82 && !f.dbw.dirty);
    serial_packet(&s, &f, &store, range, sizeof range, false, out);
    CHECK(out[2] == 0x84 && !f.dbw.dirty);
    arm(&f);
    serial_packet(&s, &f, &store, edit, sizeof edit, false, out);
    CHECK(out[2] == 0x85 && !f.dbw.dirty);
    f.in.run = false;
    tick(&f, 1);
    serial_packet(&s, &f, &store, edit, sizeof edit, false, out);
    CHECK(out[2] == 0 && f.dbw.dirty && f.dbw.cfg.ki == 40);
    serial_packet(&s, &f, &store, burn, sizeof burn, false, out);
    CHECK(out[2] == 4 && !f.dbw.dirty && f.dbw.cfg.ki == 60 && store.valid);
    f.in.bench = true;
    tick(&f, 110);
    const uint8_t zero[] = {'E', 0, 1}, full[] = {'E', 0, 2};
    serial_packet(&s, &f, &store, zero, sizeof zero, false, out);
    CHECK(out[2] == 0 && s.have_app_zero);
    serial_packet(&s, &f, &store, burn, sizeof burn, false, out);
    CHECK(out[2] == 0x85);
    position(&f, 0, 1000);
    tick(&f, 110);
    serial_packet(&s, &f, &store, full, sizeof full, false, out);
    CHECK(out[2] == 0 && !s.have_app_zero && (s.flags & DBW_CAL_APP));
    serial_packet(&s, &f, &store, burn, sizeof burn, false, out);
    CHECK(out[2] == 4 && f.dbw.calibration == 3);
}

int main(void)
{
    test_config();
    test_arming();
    test_faults();
    test_loop_and_jam();
    test_can();
    test_calibration();
    test_storage();
    test_serial();
    puts("8 groups passed: configuration, arming, fault injection, loop model, CAN, calibration, FRAM, serial");
    return 0;
}
