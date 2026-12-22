//!
//! Runs the TMC2209 driver against a real chip and logs PASS or FAIL for
//! each check: register reads and writes, the write counter, microstep
//! settings, a node that doesn't answer, and motion from the internal step
//! generator (VACTUAL), timed against the chip's microstep counter.
//!
//! Wiring: GP8 (UART1 TX) -> 1k -> PDN_UART, GP9 (UART1 RX) -> PDN_UART,
//! MS1/MS2 low (address 0), EN low, VM on (the logic runs off it). Logs go
//! out on GP0 (UART0 TX). Use one driver on the bus: the check for a node
//! that doesn't answer talks to the next address up. The motion checks run
//! without a motor too, but connect one to see it turn.
//!

const std = @import("std");
const microzig = @import("microzig");
const rp2xxx = microzig.hal;
const gpio = rp2xxx.gpio;
const time = rp2xxx.time;

const UART_StreamDevice = rp2xxx.drivers.UART_StreamDevice;
const TMC2209 = microzig.drivers.stepper.TMC2209;

const address = 0;

const log_uart = rp2xxx.uart.instance.num(0);
const log_tx_pin = gpio.num(0);

const tmc_uart = rp2xxx.uart.instance.num(1);
const tmc_tx_pin = gpio.num(8);
const tmc_rx_pin = gpio.num(9);

pub const std_options = microzig.std_options(.{
    .logFn = rp2xxx.uart.log,
});

comptime {
    _ = microzig.export_startup();
}

pub fn panic(message: []const u8, _: ?*std.lang.StackTrace, _: ?usize) noreturn {
    std.log.err("panic: {s}", .{message});
    @breakpoint();
    while (true) {}
}

var stream: UART_StreamDevice = undefined;
var driver: TMC2209 = undefined;

pub fn main() !void {
    log_tx_pin.set_function(.uart);
    log_uart.apply(.{ .clock_config = rp2xxx.clock_config });
    rp2xxx.uart.init_logger(log_uart);

    // Route the pins before enabling the UART, or its receiver starts out
    // seeing a break.
    tmc_tx_pin.set_function(.uart);
    tmc_rx_pin.set_function(.uart);
    tmc_uart.apply(.{ .clock_config = rp2xxx.clock_config });

    stream = UART_StreamDevice.init(tmc_uart, .from_ms(10));
    driver = TMC2209.init(.{ .stream = stream.stream_device(), .address = address });

    const checks = .{
        .{ "version", check_version },
        .{ "address pins", check_address_pins },
        .{ "GSTAT clears", check_gstat },
        .{ "IFCNT counts writes", check_ifcnt },
        .{ "begin sets GCONF", check_begin },
        .{ "microsteps", check_microsteps },
        .{ "silent node times out", check_silent_node },
        .{ "standstill", check_standstill },
        .{ "speed", check_speed },
        .{ "direction", check_direction },
    };

    // Repeats, so a serial terminal opened after flashing still sees a run.
    var run_number: u32 = 1;
    while (true) : (run_number += 1) {
        std.log.info("--- TMC2209 self-test, run {} ---", .{run_number});
        var failed: u32 = 0;
        inline for (checks) |c| {
            if (c[1]()) |_| {
                std.log.info("PASS {s}", .{c[0]});
            } else |err| {
                std.log.err("FAIL {s}: {t}", .{ c[0], err });
                failed += 1;
            }
        }
        driver.set_velocity(0) catch {};

        if (failed == 0) {
            std.log.info("all {} checks passed", .{checks.len});
        } else {
            std.log.err("{} of {} checks failed", .{ failed, checks.len });
        }
        time.sleep_ms(10_000);
    }
}

fn check_version() !void {
    const ioin = try driver.read(TMC2209.IOIN);
    if (ioin.version != 0x21) {
        std.log.err("  version 0x{x}, expected 0x21", .{ioin.version});
        return error.WrongVersion;
    }
}

/// MS1 and MS2 are the node address, so they must match the one we used.
fn check_address_pins() !void {
    const ioin = try driver.read(TMC2209.IOIN);
    const pins = @as(u2, @intFromBool(ioin.ms2)) << 1 | @intFromBool(ioin.ms1);
    if (pins != address) {
        std.log.err("  MS2:MS1 = {}, expected {}", .{ pins, address });
        return error.WrongAddressPins;
    }
}

/// GSTAT flags clear when written with 1. `reset` is set after power-up.
fn check_gstat() !void {
    try driver.write(TMC2209.GSTAT{ .reset = true, .drv_err = true, .uv_cp = true });
    const gstat = try driver.read(TMC2209.GSTAT);
    if (gstat.uv_cp) std.log.warn("  charge pump undervoltage: is VM low?", .{});
    if (gstat.reset or gstat.drv_err) {
        std.log.err("  GSTAT still {any}", .{gstat});
        return error.NotCleared;
    }
}

/// The chip only counts writes whose CRC checks out.
fn check_ifcnt() !void {
    const before = try driver.read(TMC2209.IFCNT);
    try driver.write(TMC2209.GCONF{});
    try driver.write(TMC2209.GCONF{});
    const after = try driver.read(TMC2209.IFCNT);
    if (after.count -% before.count != 2) {
        std.log.err("  IFCNT {} -> {}, expected +2", .{ before.count, after.count });
        return error.WritesNotCounted;
    }
}

fn check_begin() !void {
    try driver.begin(16);
    const gconf = try driver.read(TMC2209.GCONF);
    const want = TMC2209.GCONF{ .pdn_disable = true, .mstep_reg_select = true };
    if (gconf != want) {
        std.log.err("  GCONF 0x{x}, expected 0x{x}", .{ @as(u32, @bitCast(gconf)), @as(u32, @bitCast(want)) });
        return error.WrongGconf;
    }
}

/// Every power of two from 1 to 256 lands in CHOPCONF.MRES.
fn check_microsteps() !void {
    var ms: u16 = 1;
    while (ms <= 256) : (ms *= 2) {
        try driver.set_microsteps(ms);
        const chopconf = try driver.read(TMC2209.CHOPCONF);
        if (driver.microsteps != ms or chopconf.mres != TMC2209.CHOPCONF.mres_for(ms)) {
            std.log.err("  {} microsteps: MRES {}, driver says {}", .{ ms, chopconf.mres, driver.microsteps });
            return error.WrongMres;
        }
    }
}

/// A read from an address nobody has times out (the echo still comes back),
/// and leaves the bus usable.
fn check_silent_node() !void {
    var silent = TMC2209.init(.{ .stream = stream.stream_device(), .address = address +% 1 });
    if (silent.read(TMC2209.IFCNT)) |_| {
        return error.UnexpectedReply;
    } else |err| switch (err) {
        error.Timeout => {},
        else => return err,
    }
    _ = try driver.read(TMC2209.IOIN);
}

fn check_standstill() !void {
    try driver.set_velocity(0);
    time.sleep_ms(200); // standstill is flagged after 2^20 clocks
    const status = try driver.read(TMC2209.DRV_STATUS);
    try check_faults(status);
    if (!status.stst) return error.NotStopped;
}

/// Runs at a known speed and counts microsteps with MSCNT, which steps by
/// one per microstep at 256 microsteps and wraps at 1024. The internal
/// oscillator is only roughly 12 MHz, so this allows 15% and logs the
/// clock it implies (pass it as `fclk` to make speeds exact).
fn check_speed() !void {
    const speed = 5120; // microsteps/s, 6 rpm on a 200-step motor
    const counted = try run(speed);
    const ratio = counted / speed;
    std.log.info("  {d:.0} microsteps/s for {d}, clock ~{d:.2} MHz", .{ counted, speed, 12 * ratio });
    if (@abs(ratio - 1) > 0.15) return error.WrongSpeed;
}

/// A negative velocity counts MSCNT the other way.
fn check_direction() !void {
    const forward = try run(2560);
    const reverse = try run(-2560);
    if (std.math.sign(forward) == std.math.sign(reverse)) {
        std.log.err("  MSCNT moved {d:.0}/s and {d:.0}/s", .{ forward, reverse });
        return error.SameDirection;
    }
}

/// Moves for a second at `speed` microsteps/s and returns the speed MSCNT
/// saw, signed.
fn run(speed: f32) !f32 {
    try driver.set_microsteps(256);
    try driver.set_velocity(speed);
    defer driver.set_velocity(0) catch {};
    time.sleep_ms(100);

    const status = try driver.read(TMC2209.DRV_STATUS);
    try check_faults(status);
    if (status.stst) return error.NotMoving;
    if (status.ola or status.olb) std.log.warn("  open load: is the motor connected?", .{});

    // Sample often enough that MSCNT never moves half a wrap between reads:
    // at 5120 microsteps/s that allows 100 ms per read.
    const start = time.get_time_since_boot();
    var last = (try driver.read(TMC2209.MSCNT)).position;
    var total: i32 = 0;
    for (0..20) |_| {
        time.sleep_ms(50);
        const now = (try driver.read(TMC2209.MSCNT)).position;
        var delta = @as(i32, now) - last;
        if (delta > 512) delta -= 1024;
        if (delta < -512) delta += 1024;
        total += delta;
        last = now;
    }
    const elapsed_us: f32 = @floatFromInt(time.get_time_since_boot().diff(start).to_us());
    return @as(f32, @floatFromInt(total)) * 1e6 / elapsed_us;
}

fn check_faults(status: TMC2209.DRV_STATUS) !void {
    if (status.ot or status.otpw) return error.Overtemperature;
    if (status.s2ga or status.s2gb or status.s2vsa or status.s2vsb) return error.ShortCircuit;
}
