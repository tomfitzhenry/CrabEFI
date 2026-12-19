use super::*;
use acpi::{
    address::{AddressSpace, GenericAddress, MappedGas},
    aml::{Interpreter, namespace::AmlName},
    registers::{FixedRegisters, Pm1ControlRegisterBlock, Pm1EventRegisterBlock},
};
use alloc::{boxed::Box, string::ToString, sync::Arc, vec};
use core::str::FromStr;

fn interpreter() -> (Interpreter<CrabEfiHandler>, CrabEfiHandler) {
    let handler = CrabEfiHandler::default();
    let memory = Box::leak(Box::new([0u64; 512]));
    let gas = GenericAddress {
        address_space: AddressSpace::SystemMemory,
        bit_width: 32,
        bit_offset: 0,
        access_size: 3,
        address: memory.as_mut_ptr() as u64,
    };
    // SAFETY: complete, aligned RAM-backed fake register page; no real I/O.
    let event = unsafe { MappedGas::map_gas(gas, &handler) }.unwrap();
    let control = unsafe { MappedGas::map_gas(gas, &handler) }.unwrap();
    // The interpreter API requires Arc; the handler stays on this thread.
    #[expect(
        clippy::arc_with_non_send_sync,
        reason = "single-threaded host test harness"
    )]
    let registers = Arc::new(FixedRegisters {
        pm1_event_registers: Pm1EventRegisterBlock {
            pm1_event_length: 4,
            pm1a: event,
            pm1b: None,
        },
        pm1_control_registers: Pm1ControlRegisterBlock {
            pm1a: control,
            pm1b: None,
        },
    });
    let interpreter = Interpreter::new(handler.clone(), 2, registers, None);
    // The checked-in AML is generated from the adjacent, reviewable ASL.
    interpreter
        .load_table(&include_bytes!("../../../tests/fixtures/peripherals.aml")[36..])
        .unwrap();
    (interpreter, handler)
}

fn name(path: &str) -> AmlName {
    AmlName::from_str(path).unwrap()
}

fn touchpad(
    interpreter: &Interpreter<CrabEfiHandler>,
    handler: &CrabEfiHandler,
) -> Option<peripherals::Connection> {
    let path = name("\\_SB.I2C2.TPAD");
    let ids = peripherals::ids(interpreter, &path);
    peripherals::connection(interpreter, handler, &path, ids)
}

#[test]
fn resolves_relative_sources_and_distinguishes_identically_named_controllers() {
    let (interpreter, handler) = interpreter();
    let device = touchpad(&interpreter, &handler).unwrap();
    assert_eq!(device.ids, vec!["ELAN0000".to_string()]);
    assert_eq!(device.bus.path, name("\\_SB.I2C2"));
    assert_eq!((device.bus.base, device.bus.size), (0xfedc4000, 0x1000));
    assert_eq!((device.address, device.speed_hz), (0x15, 400_000));
    let (gpio, line) = device.gpio.unwrap();
    assert_eq!((gpio.base, gpio.size), (0xfed81500, 0x400));
    assert_eq!(
        line,
        peripherals::Line {
            pin: 9,
            active_low: true,
            edge: false
        }
    );
    // A resource source naming no controller is not described.
    let path = name("\\_SB.I2C2.MISS");
    assert!(peripherals::connection(&interpreter, &handler, &path, Vec::new()).is_none());
}

#[test]
fn edge_triggered_interrupts_are_described() {
    let (interpreter, handler) = interpreter();
    let path = name("\\_SB.I2C2.GSC0");
    let ids = peripherals::ids(&interpreter, &path);
    let device = peripherals::connection(&interpreter, &handler, &path, ids).unwrap();
    assert_eq!(device.ids, vec!["GOOG0005".to_string()]);
    assert_eq!(device.address, 0x50);
    assert_eq!(
        device.gpio.unwrap().1,
        peripherals::Line {
            pin: 3,
            active_low: true,
            edge: true
        }
    );
}

#[test]
fn hid_devices_carry_their_descriptor_register_from_dsm() {
    let (interpreter, handler) = interpreter();
    let path = name("\\_SB.I2C2.HIDT");
    let ids = peripherals::ids(&interpreter, &path);
    let device = peripherals::connection(&interpreter, &handler, &path, ids).unwrap();
    assert_eq!(
        device.ids,
        vec!["SYNA0001".to_string(), "PNP0C50".to_string()]
    );
    assert_eq!(device.hid_descriptor_register, Some(0x20));
    // Other devices have no HID descriptor.
    assert_eq!(
        touchpad(&interpreter, &handler)
            .unwrap()
            .hid_descriptor_register,
        None
    );
}

#[test]
fn absent_disabled_or_powered_down_devices_are_not_described() {
    for method in ["\\DSTP", "\\DSBS", "\\DSGP", "\\SLPB", "\\POFF"] {
        let (interpreter, handler) = interpreter();
        interpreter.evaluate(name(method), vec![]).unwrap();
        assert!(touchpad(&interpreter, &handler).is_none(), "{method}");
    }
}

#[cfg(feature = "ui")]
#[test]
fn a_full_mmio_device_list_does_not_stop_peripheral_discovery() {
    let (interpreter, handler) = interpreter();
    let mut info = PlatformInfo::new();
    for _ in 0..crabefi::fdt::MAX_DSDT_DEVICES {
        assert!(info.dsdt_devices.push(DsdtDevice::empty()).is_ok());
    }
    let mut connections = Vec::new();
    discover_namespace_devices(
        &interpreter,
        &handler,
        &mut info,
        &mut connections,
        &mut Vec::new(),
    );
    assert!(connections.contains(&touchpad(&interpreter, &handler).unwrap()));
}

#[test]
fn supported_mmio_devices_are_described() {
    let (interpreter, handler) = interpreter();
    let mut mmio = Vec::new();
    discover_namespace_devices(
        &interpreter,
        &handler,
        &mut PlatformInfo::new(),
        &mut Vec::new(),
        &mut mmio,
    );
    let [Peripheral::Mmio(emmc)] = mmio.as_slice() else {
        panic!("expected one MMIO peripheral");
    };
    assert_eq!(emmc.ids, vec!["AMDI0040".to_string()]);
    assert_eq!((emmc.base, emmc.size), (0xfedd5000, 0x1000));
}

#[test]
fn absent_or_powered_down_mmio_devices_are_not_described() {
    for method in ["\\DSTP", "\\SLPB", "\\POFF"] {
        let (interpreter, handler) = interpreter();
        interpreter.evaluate(name(method), vec![]).unwrap();
        let mut mmio = Vec::new();
        discover_namespace_devices(
            &interpreter,
            &handler,
            &mut PlatformInfo::new(),
            &mut Vec::new(),
            &mut mmio,
        );
        assert!(mmio.is_empty(), "{method}");
    }
}

#[test]
fn mcfg_oem_ids_select_dword_reads_only_on_the_altra() {
    assert_eq!(
        ecam_read_width(b"Ampere", b"Altra   "),
        EcamReadWidth::Dword
    );
    assert_eq!(
        ecam_read_width(b"Ampere", b"Other   "),
        EcamReadWidth::Native
    );
    assert_eq!(
        ecam_read_width(b"COREv4", b"COREBOOT"),
        EcamReadWidth::Native
    );
}

struct FakeEcam {
    memory: core::ptr::NonNull<u8>,
    layout: alloc::alloc::Layout,
}

impl FakeEcam {
    fn new() -> Self {
        let layout = alloc::alloc::Layout::from_size_align(1 << 20, 1 << 20).unwrap();
        let memory = core::ptr::NonNull::new(unsafe { alloc::alloc::alloc_zeroed(layout) })
            .expect("ECAM fixture allocation");
        Self { memory, layout }
    }

    fn write_u32(&mut self, device: u8, function: u8, offset: u16, value: u32) {
        let byte_offset =
            (usize::from(device) << 15) | (usize::from(function) << 12) | usize::from(offset);
        assert!(byte_offset + 4 <= (1 << 20));
        unsafe {
            self.memory
                .as_ptr()
                .add(byte_offset)
                .cast::<u32>()
                .write(value);
        }
    }

    fn populate_adl_lpss_i2c(&mut self, device: u8, function: u8, did: u16, bar0: u64) {
        self.write_u32(device, function, 0x00, (u32::from(did) << 16) | 0x8086);
        self.write_u32(device, function, 0x04, 0x0002);
        self.write_u32(device, function, 0x10, ((bar0 as u32) & 0xffff_fff0) | 0x4);
        self.write_u32(device, function, 0x14, (bar0 >> 32) as u32);
        self.write_u32(device, function, 0x84, 0);
    }

    fn attach(&self, handler: &mut CrabEfiHandler) {
        handler.ecam = Some(Rc::new(
            EcamAccess::new(&[PciEcamRegion {
                base: self.memory.as_ptr() as u64,
                segment: 0,
                bus_start: 0,
                bus_end: 0,
                read_width: EcamReadWidth::Native,
            }])
            .expect("valid fake ECAM region"),
        ));
    }
}

impl Drop for FakeEcam {
    fn drop(&mut self) {
        unsafe { alloc::alloc::dealloc(self.memory.as_ptr(), self.layout) };
    }
}

#[repr(C, align(4096))]
struct AlignedLpssPage([u32; 1024]);

#[test]
fn pci_intel_lpss_i2c1_resolves_goog0005() {
    let (interpreter, mut handler) = interpreter();
    let mut ecam = FakeEcam::new();
    ecam.populate_adl_lpss_i2c(0x15, 1, 0x51e9, 0xfe00_0000);
    ecam.attach(&mut handler);

    let path = name("\\_SB.PCI0.I2C1.TPMI");
    let ids = peripherals::ids(&interpreter, &path);
    let device = peripherals::connection(&interpreter, &handler, &path, ids).unwrap();
    assert_eq!(device.ids, vec!["GOOG0005".to_string()]);
    assert_eq!(device.bus.path, name("\\_SB.PCI0.I2C1"));
    assert_eq!((device.bus.base, device.bus.size), (0xfe00_0000, 0x1000));
    assert_eq!((device.address, device.speed_hz), (0x50, 400_000));
    assert!(device.gpio.is_none());

    let mut connections = Vec::new();
    discover_namespace_devices(
        &interpreter,
        &handler,
        &mut PlatformInfo::new(),
        &mut connections,
        &mut Vec::new(),
    );
    assert!(connections.contains(&device));
}

#[test]
fn pci_intel_lpss_rejects_d3_disabled_invalid_bar0_and_unknown_ids() {
    let path = name("\\_SB.PCI0.I2C1.TPMI");

    // PME_CTRL_STATUS D3 (bits [1:0] == 3).
    {
        let (interpreter, mut handler) = interpreter();
        let mut ecam = FakeEcam::new();
        ecam.populate_adl_lpss_i2c(0x15, 1, 0x51e9, 0xfe00_0000);
        ecam.write_u32(0x15, 1, 0x84, 0x3);
        ecam.attach(&mut handler);
        let ids = peripherals::ids(&interpreter, &path);
        assert!(peripherals::connection(&interpreter, &handler, &path, ids).is_none());
    }

    // PCI CMD.MEMORY_SPACE disabled.
    {
        let (interpreter, mut handler) = interpreter();
        let mut ecam = FakeEcam::new();
        ecam.populate_adl_lpss_i2c(0x15, 1, 0x51e9, 0xfe00_0000);
        ecam.write_u32(0x15, 1, 0x04, 0);
        ecam.attach(&mut handler);
        let ids = peripherals::ids(&interpreter, &path);
        assert!(peripherals::connection(&interpreter, &handler, &path, ids).is_none());
    }

    // BAR0 == 0, unaligned BAR0, and non-64-bit BAR0.
    for (bar0_lo, bar0_hi) in [(0x4u32, 0u32), (0xfe00_0804, 0), (0xfe00_0000, 0)] {
        let (interpreter, mut handler) = interpreter();
        let mut ecam = FakeEcam::new();
        ecam.populate_adl_lpss_i2c(0x15, 1, 0x51e9, 0xfe00_0000);
        ecam.write_u32(0x15, 1, 0x10, bar0_lo);
        ecam.write_u32(0x15, 1, 0x14, bar0_hi);
        ecam.attach(&mut handler);
        let ids = peripherals::ids(&interpreter, &path);
        assert!(
            peripherals::connection(&interpreter, &handler, &path, ids).is_none(),
            "bar0_lo={bar0_lo:#x}"
        );
    }

    // Unknown VID or non-allowlisted DID.
    for id_reg in [(0x51e9u32 << 16) | 0x1022, (0x1234u32 << 16) | 0x8086] {
        let (interpreter, mut handler) = interpreter();
        let mut ecam = FakeEcam::new();
        ecam.populate_adl_lpss_i2c(0x15, 1, 0x51e9, 0xfe00_0000);
        ecam.write_u32(0x15, 1, 0x00, id_reg);
        ecam.attach(&mut handler);
        let ids = peripherals::ids(&interpreter, &path);
        assert!(
            peripherals::connection(&interpreter, &handler, &path, ids).is_none(),
            "id_reg={id_reg:#x}"
        );
    }

    // Intermediate PCI-to-PCI bridge (_ADR on RP01) is rejected even if 00:00.0 matches.
    {
        let (interpreter, mut handler) = interpreter();
        let mut ecam = FakeEcam::new();
        ecam.populate_adl_lpss_i2c(0, 0, 0x51e9, 0xfe00_0000);
        ecam.attach(&mut handler);
        let bad_path = name("\\_SB.PCI0.RP01.I2CX.BAD0");
        let ids = peripherals::ids(&interpreter, &bad_path);
        assert!(peripherals::connection(&interpreter, &handler, &bad_path, ids).is_none());
    }
}

#[test]
fn pci_intel_lpss_shared_bus_reuses_one_adopted_controller() {
    let mut bar0 = Box::new(AlignedLpssPage([0u32; 1024]));
    // IC_CON: MASTER_MODE | SPEED=Fast (400 kHz) | RESTART_ENABLE | SLAVE_DISABLE
    bar0.0[0] = (1 << 0) | (2 << 1) | (1 << 5) | (1 << 6);
    bar0.0[0x1c / 4] = 100;
    bar0.0[0x20 / 4] = 120;
    bar0.0[0xfc / 4] = 0x4457_0140;
    bar0.0[0x204 / 4] = 0x3;

    let bar0_addr = bar0.0.as_mut_ptr() as u64;
    let (interpreter, mut handler) = interpreter();
    let mut ecam = FakeEcam::new();
    ecam.populate_adl_lpss_i2c(0x15, 1, 0x51e9, bar0_addr);
    ecam.attach(&mut handler);

    let tpmi_path = name("\\_SB.PCI0.I2C1.TPMI");
    let tpmi_ids = peripherals::ids(&interpreter, &tpmi_path);
    let tpmi = peripherals::connection(&interpreter, &handler, &tpmi_path, tpmi_ids).unwrap();

    let aux0_path = name("\\_SB.PCI0.I2C1.AUX0");
    let aux0_ids = peripherals::ids(&interpreter, &aux0_path);
    let aux0 = peripherals::connection(&interpreter, &handler, &aux0_path, aux0_ids).unwrap();
    assert_eq!(aux0.bus, tpmi.bus);

    let mut mismatched = aux0.clone();
    mismatched.speed_hz = 100_000;

    let adopted = unsafe { peripherals::adopt(vec![tpmi, aux0, mismatched]) };
    assert_eq!(adopted.len(), 2);
    assert!(adopted[0].is_tpm2());
    assert!(!adopted[1].is_tpm2());
}
