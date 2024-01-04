#![no_main]
#![no_std]

use core::mem::MaybeUninit;

use embedded_hal::digital::v2::OutputPin;
use rp_pico::{
    entry,
    hal::{
        self,
        gpio::{FunctionPio0, Pin, PullUp},
        multicore::{Multicore, Stack},
        pio::{PIOExt as _, Rx, ShiftDirection, Tx, ValidStateMachine},
        sio::SioFifo,
        usb::UsbBus,
        Sio,
    },
    pac, XOSC_CRYSTAL_FREQ,
};
use usb_device::{
    class_prelude::UsbBusAllocator,
    device::{UsbDeviceBuilder, UsbVidPid},
};
use usbd_serial::{SerialPort, USB_CLASS_CDC};
use z80rp2040 as _; // global logger + panicking-behavior + memory layout

const RAM_SIZE: usize = 0x10000;

const REG_DTR: usize = 0x2002;
const REG_RX: usize = 0x2001;
const REG_TX: usize = 0x2000;

#[entry]
fn entry() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = hal::clocks::init_clocks_and_plls(
        XOSC_CRYSTAL_FREQ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .ok()
    .unwrap();

    let mut sio = Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    let mut reset_pin = pins.gpio29.into_push_pull_output();
    reset_pin.set_low().unwrap();

    let mut mc = Multicore::new(&mut pac.PSM, &mut pac.PPB, &mut sio.fifo);
    let cores = mc.cores();
    let core1 = &mut cores[1];
    let core1_stack = cortex_m::singleton!(: Stack<4096> = Stack::new()).unwrap();
    let usb_bus = UsbBusAllocator::new(UsbBus::new(
        pac.USBCTRL_REGS,
        pac.USBCTRL_DPRAM,
        clocks.usb_clock,
        true,
        &mut pac.RESETS,
    ));
    core1
        .spawn(&mut core1_stack.mem, move || {
            core1_task(reset_pin, usb_bus);
        })
        .unwrap();

    let (mut pio, sm0, sm1, _, _) = pac.PIO0.split(&mut pac.RESETS);

    {
        let clk_pin: Pin<_, FunctionPio0, _> = pins.gpio28.into_function();
        let clk_pin_id = clk_pin.id().num;
        let clk_pg = pio_proc::pio_asm! {
            ".wrap_target",
            "set pins, 0",
            "set pins, 1",
            ".wrap",
        };
        let installed = pio.install(&clk_pg.program).unwrap();
        let (int, frac) = (6, 64); // 125MHz / 6.25 = 20MHz
        let (mut sm, _, _tx) = hal::pio::PIOBuilder::from_program(installed)
            .set_pins(clk_pin_id, 1)
            .clock_divisor_fixed_point(int, frac)
            .build(sm0);
        sm.set_pindirs([(clk_pin_id, hal::pio::PinDir::Output)]);
        sm.start();
    }

    let a0_pin: Pin<_, FunctionPio0, _> = pins.gpio0.into_function();
    let _a1_pin: Pin<_, FunctionPio0, _> = pins.gpio1.into_function();
    let _a2_pin: Pin<_, FunctionPio0, _> = pins.gpio2.into_function();
    let _a3_pin: Pin<_, FunctionPio0, _> = pins.gpio3.into_function();
    let _a4_pin: Pin<_, FunctionPio0, _> = pins.gpio4.into_function();
    let _a5_pin: Pin<_, FunctionPio0, _> = pins.gpio5.into_function();
    let _a6_pin: Pin<_, FunctionPio0, _> = pins.gpio6.into_function();
    let _a7_pin: Pin<_, FunctionPio0, _> = pins.gpio7.into_function();
    let _a8_pin: Pin<_, FunctionPio0, _> = pins.gpio8.into_function();
    let _a9_pin: Pin<_, FunctionPio0, _> = pins.gpio9.into_function();
    let _a10_pin: Pin<_, FunctionPio0, _> = pins.gpio10.into_function();
    let _a11_pin: Pin<_, FunctionPio0, _> = pins.gpio11.into_function();
    let _a12_pin: Pin<_, FunctionPio0, _> = pins.gpio12.into_function();
    let _a13_pin: Pin<_, FunctionPio0, _> = pins.gpio13.into_function();
    let _a14_pin: Pin<_, FunctionPio0, _> = pins.gpio14.into_function();
    let _a15_pin: Pin<_, FunctionPio0, _> = pins.gpio15.into_function();
    let d0_pin: Pin<_, FunctionPio0, _> = pins.gpio16.into_function();
    let _d1_pin: Pin<_, FunctionPio0, _> = pins.gpio17.into_function();
    let _d2_pin: Pin<_, FunctionPio0, _> = pins.gpio18.into_function();
    let _d3_pin: Pin<_, FunctionPio0, _> = pins.gpio19.into_function();
    let _d4_pin: Pin<_, FunctionPio0, _> = pins.gpio20.into_function();
    let _d5_pin: Pin<_, FunctionPio0, _> = pins.gpio21.into_function();
    let _d6_pin: Pin<_, FunctionPio0, _> = pins.gpio22.into_function();
    let _d7_pin: Pin<_, FunctionPio0, _> = pins.gpio23.into_function();
    let rfsh_pin: Pin<_, FunctionPio0, PullUp> = pins.gpio24.into_function().into_pull_type();
    let mreq_pin: Pin<_, FunctionPio0, PullUp> = pins.gpio25.into_function().into_pull_type();
    let rd_pin: Pin<_, FunctionPio0, PullUp> = pins.gpio26.into_function().into_pull_type();
    let wait_pin: Pin<_, FunctionPio0, _> = pins.gpio27.into_function();
    let a0_pin_id = a0_pin.id().num;
    let d0_pin_id = d0_pin.id().num;
    let rfsh_pin_id = rfsh_pin.id().num;
    let mreq_pin_id = mreq_pin.id().num;
    let rd_pin_id = rd_pin.id().num;
    let wait_pin_id = wait_pin.id().num;
    let mem_pg = pio_proc::pio_asm! {
        ".side_set 1 opt",
        "    wait 1 gpio 25",     // wait for RESET
        "    nop side 1",
        ".wrap_target",
        "loop:",
        "    wait 0 gpio 25",     // wait for nMREQ
        "    jmp pin write",      // if nRD is HIGH, jump to write
        "read:",
        "    in pins, 27 side 0", // read nRD + nMREQ + nRFSH + D[7:0] + A[15:0]
        "    push",
        "    mov osr ~ null",
        "    out pindirs, 8",     // set D[7:0] to output
        "    pull block",
        "    out pins, 8 side 1", // write D[7:0] to data bus
        "    wait 1 gpio 25",     // wait for end of nMREQ
        "    out pins, 8",        // clear data bus
        "    out pindirs, 8",
        "    jmp loop",
        "write:",
        "    nop",                // when write, data bus delays
        "    in pins, 27",        // read nRD + nMREQ + nRFSH + D[7:0] + A[15:0]
        "    push",
        "    wait 1 gpio 25",     // wait for end of nMREQ
        ".wrap",
    };

    let installed = pio.install(&mem_pg.program).unwrap();
    let (int, frac) = (1, 0); // 125MHz / 1 = 125MHz
    let (mut sm, rx, tx) = hal::pio::PIOBuilder::from_program(installed)
        .side_set_pin_base(wait_pin_id)
        .out_pins(d0_pin_id, 8)
        .in_pin_base(a0_pin_id)
        .jmp_pin(rd_pin_id)
        .clock_divisor_fixed_point(int, frac)
        .out_shift_direction(ShiftDirection::Right)
        .build(sm1);
    sm.set_pindirs(
        [
            (rfsh_pin_id, hal::pio::PinDir::Input),
            (mreq_pin_id, hal::pio::PinDir::Input),
            (rd_pin_id, hal::pio::PinDir::Input),
            (wait_pin_id, hal::pio::PinDir::Output),
        ]
        .into_iter()
        .chain((0..16).map(|i| (a0_pin_id + i, hal::pio::PinDir::Input)))
        .chain((0..8).map(|i| (d0_pin_id + i, hal::pio::PinDir::Input))),
    );
    sm.start();

    core0_task((tx, rx), sio.fifo);
}

fn core0_task<SM>((mut tx, mut rx): (Tx<SM>, Rx<SM>), mut fifo: SioFifo) -> !
where
    SM: ValidStateMachine,
{
    const N_RD_MASK: u32 = 1 << 26;
    const N_RFSH_MASK: u32 = 1 << 24;

    #[link_section = ".z80ram"]
    static mut RAM: MaybeUninit<[u8; RAM_SIZE]> = MaybeUninit::uninit();
    let ram = unsafe { RAM.write([0x00; RAM_SIZE]) };

    loop {
        if let Some(pins) = rx.read() {
            let addr = (pins & 0xFFFF) as usize;
            if pins & N_RD_MASK == 0 {
                // READ
                tx.write(ram[addr] as u32);
                if addr == REG_RX {
                    ram[REG_DTR] = 0;
                }
            } else {
                if pins & N_RFSH_MASK == 0 {
                    // RFSH
                    if ram[REG_DTR] == 0 {
                        if let Some(ch) = fifo.read() {
                            ram[REG_RX] = ch as u8;
                            ram[REG_DTR] = 1;
                        }
                    }
                } else {
                    // WRITE
                    let data = (pins >> 16) as u8;
                    if addr == REG_TX {
                        while !fifo.is_write_ready() {}
                        fifo.write(data as u32);
                    } else {
                        ram[addr] = data;
                    }
                }
            }
        }
    }
}

fn core1_task(mut reset_pin: impl OutputPin, usb_bus: UsbBusAllocator<UsbBus>) -> ! {
    #[link_section = ".z80reg"]
    static mut REG: MaybeUninit<[u8; 4]> = MaybeUninit::uninit();
    let reg = unsafe { REG.write([0x00; 4]) };

    let pac = unsafe { pac::Peripherals::steal() };
    let mut sio = Sio::new(pac.SIO);
    let mut serial = SerialPort::new(&usb_bus);
    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x6666, 0x0789))
        .product("Z80RP2040")
        .device_class(USB_CLASS_CDC)
        .build();
    loop {
        usb_dev.poll(&mut [&mut serial]);
        if sio.fifo.is_write_ready() {
            let mut buf = [0u8; 1];
            if let Ok(len) = serial.read(&mut buf) {
                if len > 0 {
                    sio.fifo.write_blocking(buf[0] as u32);
                }
            }
        }
        if sio.fifo.is_read_ready() {
            let data = sio.fifo.read_blocking();
            serial.write(&[data as u8]).ok();
        }

        let is_run = unsafe { core::ptr::read_volatile(&reg[0] as *const u8) != 0 };
        if is_run {
            reset_pin.set_high().ok();
        } else {
            reset_pin.set_low().ok();
        }
    }
}
