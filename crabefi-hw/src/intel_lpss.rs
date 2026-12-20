// SPDX-License-Identifier: MIT OR Apache-2.0
//! Intel LPSS wrapper for Synopsys DesignWare I2C controllers.
//!
//! Intel LPSS exposes a 4 KiB BAR0 with the DesignWare register block at
//! `0x000..0x200` and LPSS private registers at `0x200..0x300`. Before touching
//! DesignWare registers, `LPSS_RESET_CTL_REG` (`BAR0 + 0x204`) must have its
//! 2-bit host controller functional reset (`[1:0] == 0x3`, `LPSS_CNT_RST_RELEASE`;
//! DMA reset is bit 2) released by firmware and must not read as `0xFFFF_FFFF`.

use embedded_hal::delay::DelayNs;
use tock_registers::{
    interfaces::Readable, register_bitfields, register_structs, registers::ReadOnly,
};

use crate::designware::{DesignWare, Error};

/// Minimum MMIO window size for an Intel LPSS I2C BAR0 (4 KiB).
pub const LPSS_BAR_SIZE: usize = 0x1000;

register_bitfields![u32,
    Resets [
        /// 2-bit host controller functional reset (`0b11` = out of reset).
        FUNC_RESET OFFSET(0) NUMBITS(2) [
            OutOfReset = 0b11
        ]
    ]
];

register_structs! {
    PrivRegs {
        (0x000 => _dw_and_priv),
        /// LPSS_RESET_CTL_REG (`LPSS_PRIV_RESETS`) at BAR0 + 0x204.
        (0x204 => resets: ReadOnly<u32, Resets::Register>),
        (0x208 => @END),
    }
}

/// Adopt a firmware-initialized Intel LPSS DesignWare I2C controller.
///
/// Verifies `base != 0`, 4-byte alignment, `size >= 0x1000`, and
/// `LPSS_RESET_CTL_REG` (`BAR0 + 0x204`) bits `[1:0] == 0x3` before delegating
/// to [`DesignWare::attach`].
///
/// # Safety
/// The region is decoded, UC-mapped controller MMIO, exclusively owned by
/// this driver. The platform has already initialized clocks, pads, and power.
pub unsafe fn attach_i2c<D: DelayNs>(
    base: usize,
    size: usize,
    speed_hz: u32,
    delay: D,
) -> Result<DesignWare<D>, Error> {
    if base == 0 || base & 3 != 0 || size < LPSS_BAR_SIZE || base.checked_add(size).is_none() {
        return Err(Error::InvalidRegion);
    }
    // SAFETY: validated 4-byte-aligned >= 4 KiB LPSS BAR0, plus the caller's hardware contract.
    let priv_regs = unsafe { &*(base as *const PrivRegs) };
    let resets = priv_regs.resets.extract();
    if resets.get() == u32::MAX || !resets.matches_all(Resets::FUNC_RESET::OutOfReset) {
        return Err(Error::NotConfigured);
    }
    // SAFETY: LPSS reset is released; caller guarantees MMIO mapping and exclusivity.
    unsafe { DesignWare::attach(base, size, speed_hz, delay) }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct NoDelay;

    impl DelayNs for NoDelay {
        fn delay_ns(&mut self, _ns: u32) {}
    }

    fn fake_lpss_page() -> [u32; 1024] {
        let mut regs = [0u32; 1024];
        // IC_CON: MASTER_MODE | SPEED=Fast (400 kHz) | RESTART_ENABLE | SLAVE_DISABLE
        regs[0] = (1 << 0) | (2 << 1) | (1 << 5) | (1 << 6);
        // IC_FS_SCL_HCNT / IC_FS_SCL_LCNT
        regs[0x1c / 4] = 100;
        regs[0x20 / 4] = 120;
        // IC_COMP_TYPE ("DW" 0x0140)
        regs[0xfc / 4] = 0x4457_0140;
        // LPSS_RESET_CTL_REG (BAR0 + 0x204) bits [1:0] == 0x3
        regs[0x204 / 4] = 0x3;
        regs
    }

    #[test]
    fn attach_i2c_succeeds_when_lpss_reset_is_released() {
        let mut regs = fake_lpss_page();
        let base = regs.as_mut_ptr() as usize;
        let bus = unsafe { attach_i2c(base, LPSS_BAR_SIZE, 400_000, NoDelay) };
        assert!(bus.is_ok());
    }

    #[test]
    fn attach_i2c_rejects_held_in_reset_states_before_designware() {
        for reset_ctl in [0x0u32, 0x1, 0x2, u32::MAX] {
            let mut regs = [0u32; 1024];
            regs[0x204 / 4] = reset_ctl;
            let base = regs.as_mut_ptr() as usize;
            let err = unsafe { attach_i2c(base, LPSS_BAR_SIZE, 400_000, NoDelay) }
                .err()
                .expect("expected held-in-reset rejection");
            assert_eq!(err, Error::NotConfigured, "reset_ctl={reset_ctl:#x}");
        }
    }

    #[test]
    fn attach_i2c_rejects_invalid_region() {
        let mut regs = fake_lpss_page();
        let base = regs.as_mut_ptr() as usize;
        assert_eq!(
            unsafe { attach_i2c(0, LPSS_BAR_SIZE, 400_000, NoDelay) }.err(),
            Some(Error::InvalidRegion)
        );
        assert_eq!(
            unsafe { attach_i2c(base + 2, LPSS_BAR_SIZE, 400_000, NoDelay) }.err(),
            Some(Error::InvalidRegion)
        );
        assert_eq!(
            unsafe { attach_i2c(base, LPSS_BAR_SIZE - 4, 400_000, NoDelay) }.err(),
            Some(Error::InvalidRegion)
        );
    }
}
