// SPDX-License-Identifier: MIT OR Apache-2.0
//! Intel PCH GPIO pad level reader for direct-IRQ (IO-APIC GSI) pads
//! (ACPI `INTC1055`, `INT34BB`, `INT34C5`, `INT34C6`, `INTC1056`, `INTC1085`).
//!
//! Coreboot configures each direct-IRQ pad with `PAD_CFG0_ROUTE_IOAPIC` and
//! leaves its hardware-wired GSI in `PAD_CFG1[7:0]` (`INTSEL`). Scanning the
//! community's `PADBAR` array lets CrabEFI find the pad from an ACPI
//! `Interrupt()` GSI without touching IO-APIC or LAPIC state.

use core::convert::Infallible;
use embedded_hal::digital::{ErrorType, InputPin};
use tock_registers::{interfaces::Readable, register_bitfields, registers::ReadOnly};

register_bitfields![u32,
    PadCfg0 [
        RX_STATE OFFSET(1) NUMBITS(1) [],
        RX_DISABLE OFFSET(9) NUMBITS(1) [],
        MODE OFFSET(10) NUMBITS(4) [],
        ROUTE_IOAPIC OFFSET(20) NUMBITS(1) []
    ],
    PadCfg1 [
        INTSEL OFFSET(0) NUMBITS(8) []
    ]
];

/// Byte offset of the `PADBAR` register within each Intel PCH GPIO community.
const PADBAR_OFFSET: usize = 0x00c;
/// Stride of each pad's configuration block (`DW0..DW3`).
const PAD_STRIDE: usize = 16;
/// Upper bound on pads scanned per community to keep discovery bounded.
const MAX_PADS_PER_COMMUNITY: usize = 256;

/// One Intel PCH GPIO pad, read-only via `PAD_CFG_DW0.RX_STATE`.
pub struct IntelGpioPin {
    dw0: &'static ReadOnly<u32, PadCfg0::Register>,
}

impl IntelGpioPin {
    /// Scan Intel PCH GPIO community MMIO regions for a GPIO input pad routed
    /// to IO-APIC with `INTSEL == gsi`.
    ///
    /// # Safety
    /// Each `(base, size)` must describe a decoded, UC-mapped Intel PCH GPIO
    /// community MMIO window whose pads stay mapped for `'static`.
    pub unsafe fn find_by_gsi(communities: &[(usize, usize)], gsi: u32) -> Option<Self> {
        if gsi == 0 || gsi > 0xff {
            return None;
        }
        for &(base, size) in communities {
            if base == 0
                || base & 3 != 0
                || base.checked_add(size).is_none()
                || size < PADBAR_OFFSET + 4
            {
                continue;
            }
            // SAFETY: validated aligned MMIO read of the community's PADBAR register.
            let padbar = unsafe { core::ptr::read_volatile((base + PADBAR_OFFSET) as *const u32) };
            let padbar = (padbar & 0xffff) as usize;
            if padbar < PADBAR_OFFSET + 4 || padbar & 3 != 0 || padbar + PAD_STRIDE > size {
                continue;
            }
            let max_slots = ((size - padbar) / PAD_STRIDE).min(MAX_PADS_PER_COMMUNITY);
            for slot in 0..max_slots {
                let offset = padbar + slot * PAD_STRIDE;
                // SAFETY: validated aligned MMIO reads within the community window.
                let dw0_raw = unsafe { core::ptr::read_volatile((base + offset) as *const u32) };
                if dw0_raw == 0xffff_ffff {
                    continue;
                }
                let dw0 = tock_registers::LocalRegisterCopy::<u32, PadCfg0::Register>::new(dw0_raw);
                if !dw0.is_set(PadCfg0::ROUTE_IOAPIC)
                    || dw0.is_set(PadCfg0::RX_DISABLE)
                    || dw0.read(PadCfg0::MODE) != 0
                {
                    continue;
                }
                // SAFETY: offset + 4 is within the validated 16-byte pad slot.
                let dw1_raw =
                    unsafe { core::ptr::read_volatile((base + offset + 4) as *const u32) };
                let dw1 = tock_registers::LocalRegisterCopy::<u32, PadCfg1::Register>::new(dw1_raw);
                if dw1.read(PadCfg1::INTSEL) == gsi {
                    // SAFETY: aligned DW0 register inside the caller's `'static` MMIO window.
                    let reg = unsafe { &*((base + offset) as *const ReadOnly<u32, PadCfg0::Register>) };
                    return Some(Self { dw0: reg });
                }
            }
        }
        None
    }
}

impl ErrorType for IntelGpioPin {
    type Error = Infallible;
}

impl InputPin for IntelGpioPin {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(self.dw0.is_set(PadCfg0::RX_STATE))
    }

    fn is_low(&mut self) -> Result<bool, Infallible> {
        self.is_high().map(|high| !high)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;

    #[test]
    fn finds_pad_by_gsi_and_reads_rx_state() {
        // 0x800-byte mock community with PADBAR = 0x700.
        let mut mem = vec![0u32; 0x800 / 4];
        mem[PADBAR_OFFSET / 4] = 0x700;

        // Slot 0: wrong GSI (0x50), routed to IO-APIC.
        let slot0 = 0x700 / 4;
        mem[slot0] = PadCfg0::ROUTE_IOAPIC::SET.value | PadCfg0::RX_STATE::SET.value;
        mem[slot0 + 1] = 0x50;

        // Slot 1: matching GSI (0x64), but native function mode (MODE=1) -> skip.
        let slot1 = (0x700 + PAD_STRIDE) / 4;
        mem[slot1] = PadCfg0::ROUTE_IOAPIC::SET.value | PadCfg0::MODE.val(1).value;
        mem[slot1 + 1] = 0x64;

        // Slot 2: matching GSI (0x64), GPIO input, routed to IO-APIC, RX_STATE=0 (active low).
        let slot2 = (0x700 + 2 * PAD_STRIDE) / 4;
        mem[slot2] = PadCfg0::ROUTE_IOAPIC::SET.value;
        mem[slot2 + 1] = 0x64;

        let base = mem.as_ptr() as usize;
        let size = mem.len() * 4;

        let mut pin = unsafe { IntelGpioPin::find_by_gsi(&[(base, size)], 0x64) }
            .expect("should find slot 2");
        assert!(pin.is_low().unwrap());
        assert!(!pin.is_high().unwrap());

        // Flip RX_STATE high (deasserted) and verify live read.
        mem[slot2] |= PadCfg0::RX_STATE::SET.value;
        assert!(pin.is_high().unwrap());
        assert!(!pin.is_low().unwrap());

        // Unmatched GSI returns None.
        assert!(unsafe { IntelGpioPin::find_by_gsi(&[(base, size)], 0x99) }.is_none());
    }

    #[test]
    fn skips_disabled_unimplemented_and_invalid_regions() {
        let mut mem = vec![0u32; 0x800 / 4];
        mem[PADBAR_OFFSET / 4] = 0x700;

        // Slot 0: unimplemented (0xffff_ffff).
        let slot0 = 0x700 / 4;
        mem[slot0] = 0xffff_ffff;
        mem[slot0 + 1] = 0x64;

        // Slot 1: RX_DISABLE set -> skip.
        let slot1 = (0x700 + PAD_STRIDE) / 4;
        mem[slot1] = PadCfg0::ROUTE_IOAPIC::SET.value | PadCfg0::RX_DISABLE::SET.value;
        mem[slot1 + 1] = 0x64;

        // Slot 2: ROUTE_IOAPIC not set -> skip.
        let slot2 = (0x700 + 2 * PAD_STRIDE) / 4;
        mem[slot2] = 0;
        mem[slot2 + 1] = 0x64;

        let base = mem.as_ptr() as usize;
        let size = mem.len() * 4;

        assert!(unsafe { IntelGpioPin::find_by_gsi(&[(base, size)], 0x64) }.is_none());
        assert!(unsafe { IntelGpioPin::find_by_gsi(&[(base, size)], 0) }.is_none());
        assert!(unsafe { IntelGpioPin::find_by_gsi(&[(base, size)], 0x100) }.is_none());
        assert!(unsafe { IntelGpioPin::find_by_gsi(&[(0, size), (base + 1, size)], 0x64) }.is_none());
    }
}
