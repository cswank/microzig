//!
//! Driver for the TMC2209 stepper motor driver, over its single-wire UART.
//!
//! The TMC2209 also takes STEP/DIR pulses like an A4988; this driver covers
//! the UART side: reading and writing registers, and moving the motor with
//! the internal step generator (VACTUAL) so no STEP pulses are needed.
//!
//! Wiring: PDN_UART is one wire for both directions. Connect the MCU's TX to
//! it through a 1k resistor and RX directly, so the MCU hears its own
//! transmissions; the driver reads that echo back after every datagram
//! (set `echo = false` if RX isn't on the bus, which leaves reads unusable).
//! MS1/MS2 set the node address (0-3).
//!
//! Datasheet:
//! * TMC2209: https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.09.pdf
//!

const std = @import("std");
const mdf = @import("../root.zig");

pub const Config = struct {
    stream: mdf.base.StreamDevice,
    /// Node address set by MS1 (bit 0) and MS2 (bit 1).
    address: u2 = 0,
    /// Whether the MCU's RX shares the wire and hears every datagram sent.
    echo: bool = true,
    /// Full steps per revolution of the motor.
    motor_steps: u16 = 200,
    /// Clock frequency, for converting speeds to VACTUAL: the internal
    /// oscillator is 12 MHz nominal, or the frequency fed into CLK.
    fclk: u32 = 12_000_000,
};

pub const TMC2209 = struct {
    const Self = @This();

    const sync = 0x05;
    const reply_address = 0xff;
    const write_bit = 0x80;

    pub const Error = mdf.base.StreamDevice.WriteError || mdf.base.StreamDevice.ReadError ||
        error{ BadEcho, BadReply, BadCrc };

    stream: mdf.base.StreamDevice,
    address: u2,
    echo: bool,
    motor_steps: u16,
    fclk: u32,
    microsteps: u16 = 256,

    pub fn init(cfg: Config) Self {
        return .{
            .stream = cfg.stream,
            .address = cfg.address,
            .echo = cfg.echo,
            .motor_steps = cfg.motor_steps,
            .fclk = cfg.fclk,
        };
    }

    /// Takes over from the pins: PDN_UART stays a UART instead of a standby
    /// input, microsteps come from CHOPCONF (MS1/MS2 are the address) and
    /// current stays on the VREF pot. StealthChop stays on.
    pub fn begin(self: *Self, microsteps: u16) Error!void {
        try self.write(GCONF{ .pdn_disable = true, .mstep_reg_select = true });
        try self.set_microsteps(microsteps);
    }

    /// Sets the microstep resolution (1-256, rounded down to a power of two)
    /// on top of the reset chopper settings. Needs `GCONF.mstep_reg_select`.
    pub fn set_microsteps(self: *Self, microsteps: u16) Error!void {
        const mres = CHOPCONF.mres_for(microsteps);
        try self.write(CHOPCONF{ .mres = mres });
        self.microsteps = @as(u16, 256) >> mres;
    }

    /// Runs the motor from the internal step generator at a signed speed in
    /// microsteps per second; 0 stops it (and hands motion back to STEP).
    pub fn set_velocity(self: *Self, microsteps_per_s: f32) Error!void {
        try self.write(VACTUAL{ .velocity = self.vactual(microsteps_per_s) });
    }

    /// Like `set_velocity`, in revolutions per minute.
    pub fn set_rpm(self: *Self, rpm: f32) Error!void {
        const per_rev: f32 = @floatFromInt(@as(u32, self.motor_steps) * self.microsteps);
        try self.set_velocity(rpm / 60 * per_rev);
    }

    /// VACTUAL counts microsteps per 2^24 clocks.
    pub fn vactual(self: Self, microsteps_per_s: f32) i24 {
        const fclk: f32 = @floatFromInt(self.fclk);
        const v = microsteps_per_s * (1 << 24) / fclk;
        return @intFromFloat(std.math.clamp(@round(v), std.math.minInt(i24), std.math.maxInt(i24)));
    }

    /// Writes a register struct (GCONF, CHOPCONF, ...).
    pub fn write(self: *Self, reg: anytype) Error!void {
        try self.write_raw(@TypeOf(reg).address, @bitCast(reg));
    }

    /// Reads a register struct, e.g. `try driver.read(TMC2209.IOIN)`.
    pub fn read(self: *Self, comptime Reg: type) Error!Reg {
        return @bitCast(try self.read_raw(Reg.address));
    }

    pub fn write_raw(self: *Self, register: u7, data: u32) Error!void {
        var datagram: [8]u8 = .{ sync, self.address, @as(u8, register) | write_bit, 0, 0, 0, 0, 0 };
        std.mem.writeInt(u32, datagram[3..7], data, .big);
        datagram[7] = crc(datagram[0..7]);
        try self.send(&datagram);
    }

    pub fn read_raw(self: *Self, register: u7) Error!u32 {
        var request: [4]u8 = .{ sync, self.address, register, 0 };
        request[3] = crc(request[0..3]);
        try self.send(&request);

        var reply: [8]u8 = undefined;
        if (try self.stream.read(&reply) != reply.len) return error.BadReply;
        if (reply[0] != sync or reply[1] != reply_address or reply[2] != register) return error.BadReply;
        if (crc(reply[0..7]) != reply[7]) return error.BadCrc;
        return std.mem.readInt(u32, reply[3..7], .big);
    }

    /// Sends a datagram and, on a shared wire, reads back its echo. Left in
    /// the RX FIFO, echoes would overflow it after a few writes.
    fn send(self: *Self, datagram: []const u8) Error!void {
        if (try self.stream.write(datagram) != datagram.len) return error.IoError;
        if (!self.echo) return;

        var echo: [8]u8 = undefined;
        const heard = echo[0..datagram.len];
        if (try self.stream.read(heard) != heard.len) return error.BadEcho;
        if (!std.mem.eql(u8, heard, datagram)) return error.BadEcho;
    }

    /// CRC8 (x^8 + x^2 + x + 1), bytes taken LSB first.
    pub fn crc(bytes: []const u8) u8 {
        var result: u8 = 0;
        for (bytes) |byte| {
            var b = byte;
            for (0..8) |_| {
                if ((result >> 7) ^ (b & 0x01) == 1) {
                    result = (result << 1) ^ 0x07;
                } else {
                    result <<= 1;
                }
                b >>= 1;
            }
        }
        return result;
    }

    // Registers, with fields defaulting to their reset values.

    pub const GCONF = packed struct(u32) {
        pub const address = 0x00;
        i_scale_analog: bool = true,
        internal_rsense: bool = false,
        en_spreadcycle: bool = false,
        shaft: bool = false,
        index_otpw: bool = false,
        index_step: bool = false,
        pdn_disable: bool = false,
        mstep_reg_select: bool = false,
        multistep_filt: bool = true,
        test_mode: bool = false,
        _reserved: u22 = 0,
    };

    pub const GSTAT = packed struct(u32) {
        pub const address = 0x01;
        reset: bool = false,
        drv_err: bool = false,
        uv_cp: bool = false,
        _reserved: u29 = 0,
    };

    /// Counts successful writes, mod 256.
    pub const IFCNT = packed struct(u32) {
        pub const address = 0x02;
        count: u8 = 0,
        _reserved: u24 = 0,
    };

    pub const NODECONF = packed struct(u32) {
        pub const address = 0x03;
        _reserved0: u8 = 0,
        /// Reply delay, in multiples of 8 bit times (0 and 1 both mean 8).
        senddelay: u4 = 0,
        _reserved1: u20 = 0,
    };

    pub const IOIN = packed struct(u32) {
        pub const address = 0x06;
        enn: bool,
        _reserved0: u1,
        ms1: bool,
        ms2: bool,
        diag: bool,
        _reserved1: u1,
        pdn_uart: bool,
        step: bool,
        spread_en: bool,
        dir: bool,
        _reserved2: u14,
        /// 0x21 for the TMC2209.
        version: u8,
    };

    pub const IHOLD_IRUN = packed struct(u32) {
        pub const address = 0x10;
        ihold: u5 = 16,
        _reserved0: u3 = 0,
        irun: u5 = 31,
        _reserved1: u3 = 0,
        iholddelay: u4 = 1,
        _reserved2: u12 = 0,
    };

    pub const TPOWERDOWN = packed struct(u32) {
        pub const address = 0x11;
        delay: u8 = 20,
        _reserved: u24 = 0,
    };

    pub const TSTEP = packed struct(u32) {
        pub const address = 0x12;
        time: u20,
        _reserved: u12,
    };

    pub const TPWMTHRS = packed struct(u32) {
        pub const address = 0x13;
        threshold: u20 = 0,
        _reserved: u12 = 0,
    };

    pub const TCOOLTHRS = packed struct(u32) {
        pub const address = 0x14;
        threshold: u20 = 0,
        _reserved: u12 = 0,
    };

    pub const VACTUAL = packed struct(u32) {
        pub const address = 0x22;
        velocity: i24 = 0,
        _reserved: u8 = 0,
    };

    pub const SGTHRS = packed struct(u32) {
        pub const address = 0x40;
        threshold: u8 = 0,
        _reserved: u24 = 0,
    };

    pub const SG_RESULT = packed struct(u32) {
        pub const address = 0x41;
        result: u10,
        _reserved: u22,
    };

    pub const COOLCONF = packed struct(u32) {
        pub const address = 0x42;
        semin: u4 = 0,
        _reserved0: u1 = 0,
        seup: u2 = 0,
        _reserved1: u1 = 0,
        semax: u4 = 0,
        _reserved2: u1 = 0,
        sedn: u2 = 0,
        seimin: bool = false,
        _reserved3: u16 = 0,
    };

    pub const MSCNT = packed struct(u32) {
        pub const address = 0x6A;
        position: u10,
        _reserved: u22,
    };

    pub const CHOPCONF = packed struct(u32) {
        pub const address = 0x6C;
        toff: u4 = 3,
        hstrt: u3 = 5,
        hend: u4 = 0,
        _reserved0: u4 = 0,
        tbl: u2 = 0,
        vsense: bool = false,
        _reserved1: u6 = 0,
        /// Microstep resolution: 256 >> mres, see `mres_for`.
        mres: u4 = 0,
        intpol: bool = true,
        dedge: bool = false,
        diss2g: bool = false,
        diss2vs: bool = false,

        pub fn mres_for(microsteps: u16) u4 {
            const ms = std.math.clamp(microsteps, 1, 256);
            return @intCast(8 - std.math.log2_int(u16, ms));
        }
    };

    pub const DRV_STATUS = packed struct(u32) {
        pub const address = 0x6F;
        otpw: bool,
        ot: bool,
        s2ga: bool,
        s2gb: bool,
        s2vsa: bool,
        s2vsb: bool,
        ola: bool,
        olb: bool,
        t120: bool,
        t143: bool,
        t150: bool,
        t157: bool,
        _reserved0: u4,
        cs_actual: u5,
        _reserved1: u9,
        stealth: bool,
        stst: bool,
    };

    pub const PWMCONF = packed struct(u32) {
        pub const address = 0x70;
        pwm_ofs: u8 = 36,
        pwm_grad: u8 = 0,
        pwm_freq: u2 = 1,
        pwm_autoscale: bool = true,
        pwm_autograd: bool = true,
        freewheel: u2 = 0,
        _reserved: u2 = 0,
        pwm_reg: u4 = 1,
        pwm_lim: u4 = 12,
    };
};

const TestDevice = mdf.base.StreamDevice.TestDevice;

fn test_driver(td: *TestDevice, cfg: Config) TMC2209 {
    td.connected = true;
    var c = cfg;
    c.stream = td.stream_device();
    return .init(c);
}

test "crc" {
    // A GCONF read request for node 0, from the datasheet's examples.
    try std.testing.expectEqual(0x48, TMC2209.crc(&.{ 0x05, 0x00, 0x00 }));
}

test "register reset values" {
    try std.testing.expectEqual(0x00000101, @as(u32, @bitCast(TMC2209.GCONF{})));
    try std.testing.expectEqual(0x10000053, @as(u32, @bitCast(TMC2209.CHOPCONF{})));
    try std.testing.expectEqual(0x00011F10, @as(u32, @bitCast(TMC2209.IHOLD_IRUN{})));
    try std.testing.expectEqual(0xC10D0024, @as(u32, @bitCast(TMC2209.PWMCONF{})));
}

test "mres" {
    const mres_for = TMC2209.CHOPCONF.mres_for;
    try std.testing.expectEqual(0, mres_for(256));
    try std.testing.expectEqual(5, mres_for(8));
    try std.testing.expectEqual(8, mres_for(1));
    try std.testing.expectEqual(8, mres_for(0));
    try std.testing.expectEqual(4, mres_for(20));
}

test "write without echo" {
    var td = TestDevice.init(null, true);
    defer td.deinit();
    var driver = test_driver(&td, .{ .stream = undefined, .address = 3, .echo = false });

    try driver.set_microsteps(16);

    try std.testing.expectEqual(16, driver.microsteps);
    var sent: [8]u8 = .{ 0x05, 0x03, 0xEC, 0x14, 0x00, 0x00, 0x53, 0 };
    sent[7] = TMC2209.crc(sent[0..7]);
    try td.expect_sent(&sent);
}

test "write reads back its echo" {
    var sent: [8]u8 = .{ 0x05, 0x00, 0xA2, 0x00, 0x00, 0x04, 0x5A, 0 };
    sent[7] = TMC2209.crc(sent[0..7]);

    var td = TestDevice.init(&sent, true);
    defer td.deinit();
    var driver = test_driver(&td, .{ .stream = undefined });

    try driver.write(TMC2209.VACTUAL{ .velocity = 0x045A });

    try td.expect_sent(&sent);
    try td.expect_all_input_consumed();
}

test "bad echo" {
    const heard = [_]u8{ 0x00, 0x05, 0x00, 0xA2, 0x00, 0x00, 0x00, 0x00 };
    var td = TestDevice.init(&heard, true);
    defer td.deinit();
    var driver = test_driver(&td, .{ .stream = undefined });

    try std.testing.expectError(error.BadEcho, driver.set_velocity(0));
}

test "read" {
    var reply: [8]u8 = .{ 0x05, 0xFF, 0x02, 0x00, 0x00, 0x00, 0x07, 0 };
    reply[7] = TMC2209.crc(reply[0..7]);
    const request = [_]u8{ 0x05, 0x00, 0x02, TMC2209.crc(&.{ 0x05, 0x00, 0x02 }) };

    var td = TestDevice.init(&(request ++ reply), true);
    defer td.deinit();
    var driver = test_driver(&td, .{ .stream = undefined });

    const ifcnt = try driver.read(TMC2209.IFCNT);

    try std.testing.expectEqual(7, ifcnt.count);
    try td.expect_sent(&request);
    try td.expect_all_input_consumed();
}

test "read with bad crc" {
    const reply = [_]u8{ 0x05, 0xFF, 0x02, 0x00, 0x00, 0x00, 0x07, 0x00 };
    var td = TestDevice.init(&reply, true);
    defer td.deinit();
    var driver = test_driver(&td, .{ .stream = undefined, .echo = false });

    try std.testing.expectError(error.BadCrc, driver.read(TMC2209.IFCNT));
}

test "rpm to vactual" {
    var td = TestDevice.init(null, true);
    defer td.deinit();
    var driver = test_driver(&td, .{ .stream = undefined, .echo = false });
    driver.microsteps = 8;

    // 30 rpm at 1600 microsteps/rev is 800 microsteps/s: 800 * 2^24 / 12 MHz.
    try driver.set_rpm(-30);

    var sent: [8]u8 = .{ 0x05, 0x00, 0xA2, 0, 0, 0, 0, 0 };
    std.mem.writeInt(u32, sent[3..7], @bitCast(@as(i32, -1118)), .big);
    sent[3] = 0; // VACTUAL is 24 bits
    sent[7] = TMC2209.crc(sent[0..7]);
    try td.expect_sent(&sent);
}
