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
            core1_task(usb_bus);
        })
        .unwrap();

    let mut reset_pin = pins.gpio29.into_push_pull_output();
    reset_pin.set_low().unwrap();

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
        let (int, frac) = (5, 64); // 125MHz / 6.25 = 20MHz
        let (mut sm, _, _tx) = hal::pio::PIOBuilder::from_program(installed)
            .set_pins(clk_pin_id, 1)
            .clock_divisor_fixed_point(int, frac)
            .build(sm0);
        sm.set_pindirs([(clk_pin_id, hal::pio::PinDir::Output)]);
        sm.start();
    }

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
    let d0_pin_id = d0_pin.id().num;
    let rfsh_pin_id = rfsh_pin.id().num;
    let mreq_pin_id = mreq_pin.id().num;
    let rd_pin_id = rd_pin.id().num;
    let wait_pin_id = wait_pin.id().num;
    let mem_pg = pio_proc::pio_asm! {
        ".side_set 1 opt",
        "    wait 1 gpio 25",
        "    nop side 1",
        ".wrap_target",
        "    wait 0 gpio 25",
        "    jmp pin nonrfsh",
        "    jmp next",
        "nonrfsh:",
        "    nop side 0",
        "    in pins, 11", // read nRD + nRFSH + nMREQ + D0..7
        "    push",
        "    pull ifempty block",
        "    out pindirs, 8",
        "    out pins, 8",
        "next:",
        "    wait 1 gpio 25 side 1",
        "    out pins, 8", // clear data bus
        "    out pindirs, 8",
        ".wrap",
    };

    let installed = pio.install(&mem_pg.program).unwrap();
    let (int, frac) = (1, 0); // 125MHz / 1 = 125MHz
    let (mut sm, rx, tx) = hal::pio::PIOBuilder::from_program(installed)
        .side_set_pin_base(wait_pin_id)
        .out_pins(d0_pin_id, 8)
        .in_pin_base(d0_pin_id)
        .jmp_pin(rfsh_pin_id)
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
        .chain((0..8).map(|i| (d0_pin_id + i, hal::pio::PinDir::Input))),
    );
    sm.start();

    let _a0 = pins.gpio0.into_floating_input();
    let _a1 = pins.gpio1.into_floating_input();
    let _a2 = pins.gpio2.into_floating_input();
    let _a3 = pins.gpio3.into_floating_input();
    let _a4 = pins.gpio4.into_floating_input();
    let _a5 = pins.gpio5.into_floating_input();
    let _a6 = pins.gpio6.into_floating_input();
    let _a7 = pins.gpio7.into_floating_input();
    let _a8 = pins.gpio8.into_floating_input();
    let _a9 = pins.gpio9.into_floating_input();
    let _a10 = pins.gpio10.into_floating_input();
    let _a11 = pins.gpio11.into_floating_input();
    let _a12 = pins.gpio12.into_floating_input();
    let _a13 = pins.gpio13.into_floating_input();
    let _a14 = pins.gpio14.into_floating_input();
    let _a15 = pins.gpio15.into_floating_input();

    core0_task(reset_pin, (tx, rx), sio.fifo);
}

const GPIO_IN_ADDR: u32 = 0xd0000000 + 0x004;
const GPIO_IN_PTR: *const u32 = GPIO_IN_ADDR as *const u32;

fn core0_task<SM>(
    mut reset_pin: impl OutputPin,
    (mut tx, mut rx): (Tx<SM>, Rx<SM>),
    mut fifo: SioFifo,
) -> !
where
    SM: ValidStateMachine,
{
    #[link_section = ".z80ram"]
    static mut RAM: MaybeUninit<[u8; RAM_SIZE]> = MaybeUninit::uninit();
    let ram = unsafe { RAM.write([0x00; RAM_SIZE]) };

    #[link_section = ".z80reg"]
    static mut REG: MaybeUninit<[u8; 4]> = MaybeUninit::uninit();
    let reg = unsafe { REG.write([0x00; 4]) };

    loop {
        let is_run = unsafe { core::ptr::read_volatile(&reg[0] as *const u8) != 0 };
        if is_run {
            reset_pin.set_high().ok();
        } else {
            reset_pin.set_low().ok();
        }

        while let Some(in_pins) = rx.read() {
            let gpio = unsafe { core::ptr::read_volatile(GPIO_IN_PTR) };
            let addr = (gpio & 0xFFFF) as usize;
            if (in_pins & 0b100_00000000) == 0 {
                // READ
                let value = ram[addr];
                tx.write((value as u32) << 8 | 0xFF);
                if addr == REG_RX {
                    ram[REG_DTR] = 0;
                }
            } else {
                // WRITE
                tx.write(0);
                let data = (in_pins & 0xFF) as u8;
                if addr == REG_TX {
                    fifo.write(data as u32);
                } else {
                    ram[addr] = data;
                }
            }
        }
        if ram[REG_DTR] == 0 {
            if let Some(ch) = fifo.read() {
                ram[REG_RX] = ch as u8;
                ram[REG_DTR] = 1;
            }
        }
    }
}

fn core1_task(usb_bus: UsbBusAllocator<UsbBus>) -> ! {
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
    }
}
