//!
//! Spins a TMC2209 back and forth over its UART, with no STEP/DIR pins.
//!
//! Wiring: GP8 (UART1 TX) -> 1k -> PDN_UART, GP9 (UART1 RX) -> PDN_UART,
//! MS1/MS2 low (address 0), EN low. Logs go out on GP0 (UART0 TX).
//!

const std = @import("std");
const microzig = @import("microzig");
const rp2xxx = microzig.hal;
const gpio = rp2xxx.gpio;
const time = rp2xxx.time;

const UART_StreamDevice = rp2xxx.drivers.UART_StreamDevice;
const TMC2209 = microzig.drivers.stepper.TMC2209;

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

pub fn main() !void {
    log_tx_pin.set_function(.uart);
    log_uart.apply(.{ .clock_config = rp2xxx.clock_config });
    rp2xxx.uart.init_logger(log_uart);

    // Route the pins before enabling the UART, or its receiver starts out
    // seeing a break.
    tmc_tx_pin.set_function(.uart);
    tmc_rx_pin.set_function(.uart);
    tmc_uart.apply(.{ .clock_config = rp2xxx.clock_config });

    var stream = UART_StreamDevice.init(tmc_uart, .from_ms(10));
    var driver = TMC2209.init(.{ .stream = stream.stream_device() });

    const ioin = try driver.read(TMC2209.IOIN);
    std.log.info("TMC2209 version 0x{x}", .{ioin.version});

    try driver.begin(8);
    const ifcnt = try driver.read(TMC2209.IFCNT);
    std.log.info("writes so far: {}", .{ifcnt.count});

    var rpm: f32 = 60;
    while (true) {
        std.log.info("{d} rpm", .{rpm});
        try driver.set_rpm(rpm);
        time.sleep_ms(3000);
        rpm = -rpm;
    }
}
