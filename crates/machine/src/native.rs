//! Parts of the V-Synth XT OS 2.02's voice renderer, done by the host.
//!
//! When the CPU comes to one of the places in [`ROUTINES`], the host does the work of the code there on the same
//! memory, and the CPU goes on behind it. Each routine leaves in memory what the OS's own code would, to the
//! bit. (On arm64 a multiply-add rounds once and not twice; that differs about once in 2^29.) The clock moves
//! on by less than the OS's own code would take, so the emulated CPU has time for more voices.
//!
//! The common case is enough: where a frame would need more, such as a loop point of a sample, a routine stops
//! before it, with everything as the OS has it at that place, and the OS's own code does that frame.
//!
//! Every routine is used only where the memory holds the code it was written for. The OS's filter table is read
//! from there and is not in this file.
//!
//! [`check`] compares a routine with the OS's code.

use sh4::{Bus, Cpu};

use crate::board::Board;

/// RAM as a routine sees it: physical addresses, and `None` outside.
pub(crate) trait Ram {
    fn load<const N: usize>(&mut self, at: u32) -> Option<[u8; N]>;
    fn load_some(&mut self, at: u32, bytes: &mut [u8]) -> Option<()>;
    /// `look` at `SPAN` bytes at most from `at`, with the weights of [`TAPS`].
    #[inline(always)]
    fn look<R>(&mut self, at: u32, len: usize, look: impl FnOnce(&[u8], &[u8]) -> R) -> Option<R> {
        let (mut bytes, mut taps) = ([0; SPAN], [0; 0x600]);
        self.load_some(at, &mut bytes[..len])?;
        self.load_some(TAPS, &mut taps)?;
        Some(look(&bytes[..len], &taps))
    }
    /// At most a page.
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]);
    fn store_some(&mut self, at: u32, bytes: &[u8]);
    /// Whether the picture that the display shows has `len` bytes at `at`, for [`Ram::show`].
    fn shows(&self, _at: u32, _len: usize) -> bool {
        false
    }
    fn show(&mut self, _at: u32, _bytes: &[u8]) {}
    /// Up to 64 of them.
    #[inline(always)]
    fn store_floats(&mut self, at: u32, floats: &[f32]) {
        let mut bytes = [0; 256];
        for (b, f) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(floats) {
            *b = f.to_le_bytes();
        }
        self.store_some(at, &bytes[..4 * floats.len()]);
    }
}

impl Ram for Board {
    #[inline(always)]
    fn load<const N: usize>(&mut self, at: u32) -> Option<[u8; N]> {
        self.ram_slice(at & PHYS, N)?.first_chunk().copied()
    }
    #[inline(always)]
    fn load_some(&mut self, at: u32, bytes: &mut [u8]) -> Option<()> {
        bytes.copy_from_slice(self.ram_slice(at & PHYS, bytes.len())?);
        Some(())
    }
    #[inline(always)]
    fn look<R>(&mut self, at: u32, len: usize, look: impl FnOnce(&[u8], &[u8]) -> R) -> Option<R> {
        Some(look(self.ram_slice(at & PHYS, len)?, self.ram_slice(TAPS & PHYS, 0x600)?))
    }
    #[inline(always)]
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]) {
        self.put_few(at & PHYS, bytes);
    }
    #[inline(always)]
    fn store_some(&mut self, at: u32, bytes: &[u8]) {
        self.put(at & PHYS, bytes);
    }
    fn shows(&self, at: u32, len: usize) -> bool {
        self.picture_index(at & PHYS, len).is_some()
    }
    fn show(&mut self, at: u32, bytes: &[u8]) {
        if let Some(i) = self.picture_index(at & PHYS, bytes.len()) {
            self.video.write_some(i, bytes);
        }
    }
    #[inline(always)]
    fn store_floats(&mut self, at: u32, floats: &[f32]) {
        self.put_floats(at & PHYS, floats);
    }
}

const PHYS: u32 = 0x1FFF_FFFF;
/// Frames per step of the OS.
const STEP: usize = 32;
/// Offset of the PCM oscillator's own part.
const PCM: u32 = 0xe8;
/// Distance of the second channel's bands.
const RIGHT: u32 = 0x1c8;
/// The table of [`band`]: six weights for each of 64 places between two samples.
const TAPS: u32 = 0x8950_ee00;
/// The most bytes of samples that a band reads in one go; more frames go in another.
const SPAN: usize = 1024;

/// What a routine did.
struct Done {
    /// Where the CPU goes on.
    pc: u32,
    /// The steps the OS's own code takes for this, about.
    steps: u64,
}

/// A place where the host takes over, and the code it stands for, as ranges with their FNV-1a sums.
struct Entry {
    pc: u32,
    code: &'static [(u32, u32, u64)],
}

const FEED: (u32, u32, u64) = (0x8950_f400, 0x60, 0xff65_754e_b869_d2f6);

/// The same backwards: the end of a frame of the lower bands, and the feed.
const BACK: [(u32, u32, u64); 2] = [
    (0x8950_eb28, 0x32, 0x44fe_78df_cb84_63fe),
    (0x8950_f4c0, 0x28, 0x092f_28ec_cdc8_5d68),
];

/// What calls the loops of the bands one after the other.
const GLUE: [(u32, u32, u64); 3] =
    [(0x8950_e700, 0x4c, 0x61d9_3e5b_04c5_77e7), (0x8950_e758, 0x8, 0x09c6_2b37_7e9e_bf51), (0x8950_ea90, 0x8, 0xe0a6_aff4_c08d_cd40)];
const BANDS: [(u32, u32, u64); 3] = [
    (0x8950_eab0, 0x78, 0xb8c8_0f70_6d6b_e123),
    (0x8950_eb60, 0x2a0, 0x6fe5_52e4_aa01_5a5b),
    (TAPS, 0x600, 0x59bb_9c54_9be5_6711),
];

const ROUTINES: [Entry; 61] = [
    Entry { pc: 0x894f_5720, code: &[(0x894f_5720, 0x138, 0x3190_6dcb_1686_f5aa)] },
    Entry {
        pc: 0x8950_7520,
        code: &[(0x8950_7520, 0x3e0, 0x357a_8136_1e87_0558), (0x8950_7a50, 0xc, 0xe33b_60f7_89b2_4ea4)],
    },
    Entry {
        pc: 0x8950_c57c,
        code: &[
            (0x8950_c570, 0xe0, 0x15a3_3121_4ce6_1c47),
            (0x8950_c7c8, 0x4, 0x4b72_af7f_9c5c_e050),
            (0x8950_c650, 0xd4, 0x56ca_8fd5_fc77_4090),
            (0x8950_c720, 0x74, 0x18ca_c0be_0b31_c012),
            (0x8950_c7a0, 0x28, 0x6700_008e_415b_2fdb),
        ],
    },
    Entry {
        pc: 0x8950_cdbe,
        code: &[
            (0x8950_cdbe, 0x692, 0x038f_def3_4c9d_1fc5),
            (0x8950_d460, 0x38, 0x12e0_fcd7_ea4a_1a0d),
            (0x8950_d4c0, 0xbe, 0xa00e_b3ee_0f77_b297),
            (0x8950_d5a0, 0x14c, 0xd149_696e_d45d_8d50),
            (0x8950_d6f0, 0x58, 0x7557_9e2d_5610_4fee),
            (0x8950_d860, 0x1c, 0x5fd3_d0c7_df57_42f5),
        ],
    },
    Entry {
        pc: 0x8950_e7c6,
        code: &[
            GLUE[0],
            GLUE[1],
            GLUE[2],
            (0x8950_e7c0, 0x58, 0x0e76_dc61_8c9f_2aac),
            (0x8950_e820, 0x30, 0x4661_4e47_c0b3_6935),
            (0x8950_db38, 0x8, 0x79f7_c869_410b_1403),
            (0x8950_e980, 0x128, 0xa7d9_e1be_8676_fde9),
            BANDS[0],
            BANDS[1],
            BANDS[2],
            FEED,
            BACK[0],
            BACK[1],
        ],
    },
    Entry { pc: 0x8950_eab8, code: &[GLUE[0], GLUE[1], GLUE[2], BANDS[0], BANDS[1], BANDS[2], FEED, BACK[0], BACK[1]] },
    Entry { pc: 0x894f_e450, code: &[(0x894f_e450, 0x22e, 0xb7ae_a878_e48b_a2b0)] },
    Entry {
        pc: 0x8950_dbe0,
        code: &[
            (0x8950_dbe0, 0x66, 0x1544_88a6_6178_52fb),
            (0x8950_dc48, 0x5e, 0x55d9_6745_a6de_5884),
            (0x8950_dcb0, 0xdc, 0x9f0a_db3b_a1fd_ea20),
            (0x8950_ddcc, 0x404, 0x1f7b_8a54_bf66_7fa1),
        ],
    },
    Entry {
        pc: 0x8950_0e60,
        code: &[(0x8950_0e60, 0xe8, 0xde24_62e2_59ee_3e7a), (0x8950_0f90, 0x2c, 0x171d_d92f_a196_998c)],
    },
    Entry { pc: 0x894f_e9c0, code: &[(0x894f_e9c0, 0x212, 0x9052_2af9_e922_0f3f)] },
    Entry { pc: 0x894f_1540, code: &[(0x894f_08f0, 0x54, 0xfa8a_d61f_6a2a_dbe1), (0x894f_09b0, 0x5e, 0xf1f1_6bd3_331e_d96b), (0x894f_0ab8, 0x8, 0x7479_0a30_8d3b_07d0), (0x894f_0acc, 0x4, 0xd5d5_887b_f3fa_f31e), (0x894f_1540, 0x46, 0x4607_1aef_8852_2eca)] },
    Entry { pc: 0x894d_b220, code: &[(0x894d_b220, 0x72, 0x21ae_d46c_79be_db17), (0x894d_b3c0, 0xc, 0x2252_67f7_6891_6027)] },
    Entry { pc: 0x894d_b2b0, code: &[(0x894d_b2b0, 0x6c, 0x6b71_5e99_3fa6_4b71), (0x894d_b3cc, 0x8, 0xdfc7_54b9_9d39_d02f)] },
    Entry { pc: 0x894d_b3e0, code: &[(0x894d_b3e0, 0x28c, 0xe3e0_8adc_9c1e_db6f), (0x894d_b6b0, 0x1c, 0x6cb2_4af1_7a55_74b7)] },
    Entry { pc: 0x8952_7d80, code: &[(0x8952_7d80, 0x64, 0xd014_80f0_c6fc_5bd2), (0x8952_7df0, 0x4, 0xc1fd_686c_c90d_8de2)] },
    Entry { pc: 0x8952_7e00, code: &[(0x8952_7e00, 0x5e, 0x7af2_9b55_5d50_7528), (0x8952_7e60, 0x4, 0x1d40_290d_fa20_c0be), (0x8952_7e70, 0x4, 0xc1fd_686c_c90d_8de2)] },
    Entry { pc: 0x894a_7c30, code: &[(0x894a_7c30, 0x56, 0x17ab_ba4b_9c22_17fe)] },
    Entry { pc: 0x894f_4e78, code: &[(0x894f_4e78, 0x26, 0x76ed_86cc_3e6b_7364)] },
    Entry {
        pc: 0x8950_0786,
        code: &[(0x8950_0786, 0x136, 0xfa37_22c6_ab30_754c)],
    },
    Entry {
        pc: 0x8950_79c0,
        code: &[(0x8950_4910, 0x36, 0x7bda_b4ab_e496_95c8), (0x8950_4950, 0x64, 0x97c1_5187_a0e7_1818), (0x8950_4a34, 0x8, 0xeef7_3a30_e06d_b46a), (0x8950_79c0, 0x134, 0x11d7_ea71_2b07_f2ea), (0x8950_7d20, 0x18, 0xf430_9735_dfa4_4f21)],
    },
    Entry {
        pc: 0x894f_a926,
        code: &[(0x894f_a926, 0xa4, 0x013d_aa65_4a89_06cd)],
    },
    Entry {
        pc: 0x894f_dac4,
        code: &[(0x894f_daac, 0xc, 0x36d8_4555_20a9_1165), (0x894f_dac0, 0x4, 0x3e29_99d7_ab2a_c84c), (0x894f_dac4, 0x392, 0x686c_a8a2_3e67_5f71)],
    },
    Entry {
        pc: 0x8950_80b4,
        code: &[(0x8950_80b4, 0x1c, 0x1e65_8341_10f4_2cbb), (0x8950_80dc, 0xb8, 0x77ee_45ca_55bf_4263)],
    },
    Entry {
        pc: 0x8950_83c2,
        code: &[(0x8950_83c2, 0x2a, 0x849d_5912_1123_5d37), (0x8950_83f8, 0xe6, 0x14a7_3b90_51df_bbf4)],
    },
    Entry {
        pc: 0x8950_2066,
        code: &[(0x8950_2066, 0xa4, 0x39f7_8220_e2b9_46dd)],
    },
    Entry {
        pc: 0x8950_213e,
        code: &[(0x8950_213e, 0xa4, 0xe664_7b9d_1b0e_6d3d)],
    },
    Entry {
        pc: 0x8950_2216,
        code: &[(0x8950_2216, 0x9c, 0x13ca_f0ae_5648_60b9)],
    },
    Entry {
        pc: 0x8950_22e6,
        code: &[(0x8950_22e6, 0xac, 0xda05_f6a9_ea49_1bb9)],
    },
    Entry {
        pc: 0x8950_23c6,
        code: &[(0x8950_23c6, 0xac, 0x6b9a_26e6_3e9f_9abd)],
    },
    Entry {
        pc: 0x8950_24a8,
        code: &[(0x8950_24a8, 0x64, 0x92ee_9e9c_f501_2755)],
    },
    Entry {
        pc: 0x894f_ac3c,
        code: &[(0x894f_ac3c, 0x15a, 0x8c47_339a_e60a_eda2)],
    },
    Entry {
        pc: 0x8952_7bc2,
        code: &[(0x8952_7bc2, 0x68, 0xc192_0140_8f27_621b)],
    },
    Entry {
        pc: 0x8952_7aee,
        code: &[(0x8952_7aee, 0x62, 0xfa3f_1c9a_69d4_406a)],
    },
    Entry {
        pc: 0x8950_1992,
        code: &[(0x8950_1992, 0xd8, 0xa4c6_9f37_6256_7f57)],
    },
    Entry {
        pc: 0x8950_1ada,
        code: &[(0x8950_1ada, 0xf0, 0x57f9_189a_0d9c_4fd1)],
    },
    Entry {
        pc: 0x8950_3cf4,
        code: &[(0x8950_3cf4, 0x1de, 0x1c92_4a1f_acd4_0b9c)],
    },
    Entry {
        pc: 0x8931_ea84,
        code: &[(0x8931_ea84, 0xb4, 0x45c2_ffea_4d32_39d5)],
    },
    Entry {
        pc: 0x8931_df78,
        code: &[(0x8931_df78, 0x90, 0x5094_c3b1_2e64_4070)],
    },
    Entry {
        pc: 0x8931_e052,
        code: &[(0x8931_e052, 0x1be, 0x5481_4773_84de_2a1c)],
    },
    Entry {
        pc: 0x894d_f94a,
        code: &[(0x8947_d310, 0x8, 0x78d5_62a3_e5da_70e6), (0x8947_d3d0, 0x4, 0x5e26_bf06_2d40_a517), (0x8948_17b0, 0x40, 0x01fc_489e_c872_b206), (0x8948_1860, 0x48, 0x8288_f1b6_a043_28e4), (0x8948_1a20, 0x4, 0x3b32_acb6_c2e4_b22d), (0x8948_4310, 0x12, 0x3808_5a8b_4100_b7c7), (0x8948_4540, 0x8, 0xc9b7_70a9_485d_22b5), (0x894d_f94a, 0x112, 0x2fb2_4592_7c56_3c21), (0x894d_fb28, 0x10, 0xc722_f6a7_9ab8_3504)],
    },
    Entry {
        pc: 0x8802_868a,
        code: &[(0x8802_868a, 0x36, 0x73cd_134e_fe8c_9291)],
    },
    Entry {
        pc: 0x8931_d910,
        code: &[(0x8931_d910, 0x10, 0x7411_4cdf_a7eb_5aef), (0x8931_05d0, 0x6, 0x4c93_e3cb_feff_3d51), (0x8931_07c4, 0x4, 0x9f12_d66a_e1e1_32ba), (0x8952_fedc, 0x5e, 0x96f1_a75d_8162_add1)],
    },
    Entry {
        pc: 0x8948_0dca,
        code: &[(0x8948_0dca, 0x14, 0x25c7_15e6_ab9e_c40e)],
    },
    Entry {
        pc: 0x8931_5cb0,
        code: &[(0x8931_5cb0, 0x8c, 0x5ead_4ca6_f0a4_fafe), (0x8931_5e10, 0x4, 0x2b40_267e_688d_316d), (0x8932_7f00, 0x42, 0x1859_03d4_259c_7b51)],
    },
    Entry {
        pc: 0x8947_d310,
        code: &[(0x8947_d310, 0x8, 0x78d5_62a3_e5da_70e6), (0x8947_d3d0, 0x4, 0x5e26_bf06_2d40_a517), (0x8948_17b0, 0x40, 0x01fc_489e_c872_b206), (0x8948_1860, 0x48, 0x8288_f1b6_a043_28e4), (0x8948_1a20, 0x4, 0x3b32_acb6_c2e4_b22d), (0x8948_4310, 0x12, 0x3808_5a8b_4100_b7c7), (0x8948_4540, 0x8, 0xc9b7_70a9_485d_22b5)],
    },
    Entry {
        pc: 0x894e_0750,
        code: &[(0x8947_d310, 0x8, 0x78d5_62a3_e5da_70e6), (0x8947_d3d0, 0x4, 0x5e26_bf06_2d40_a517), (0x8948_17b0, 0x40, 0x01fc_489e_c872_b206), (0x8948_1860, 0x48, 0x8288_f1b6_a043_28e4), (0x8948_1a20, 0x4, 0x3b32_acb6_c2e4_b22d), (0x8948_4310, 0x12, 0x3808_5a8b_4100_b7c7), (0x8948_4540, 0x8, 0xc9b7_70a9_485d_22b5), (0x894e_0750, 0x98, 0x6268_0202_5996_5505), (0x894e_0840, 0xc, 0xbd4d_2626_d8c2_8085), (0x8947_9810, 0x4a, 0xabbb_aece_105d_1edd), (0x8947_9a00, 0x4, 0x5233_9d02_fd29_de6d)],
    },
    Entry {
        pc: 0x894e_6ea0,
        code: &[(0x894e_6a90, 0x618, 0xb805_62c5_ba7c_ad8e)],
    },
    Entry {
        pc: 0x894e_6fc0,
        code: &[(0x894e_6a90, 0x618, 0xb805_62c5_ba7c_ad8e)],
    },
    Entry {
        pc: 0x894d_96d0,
        code: &[(0x894d_96d0, 0x7a, 0x310a_7ca6_d013_e1ed)],
    },
    Entry {
        pc: 0x8952_f3fc,
        code: &[(0x8952_f3fc, 0x38, 0xba86_c0bc_4abd_6ab2)],
    },
    Entry {
        pc: 0x8936_e360,
        code: &[(0x8936_e360, 0x72, 0x5316_c064_59c3_15af)],
    },
    Entry {
        pc: 0x8932_20c0,
        code: &[(0x8932_20c0, 0x40, 0x001e_f367_a49e_ad84), (0x8932_2154, 0x4, 0xa2d7_afad_bfa6_a852), (0x8932_2174, 0x10, 0x759d_1453_4896_2715), (0x8932_a280, 0x64, 0xfcd8_d550_e4d3_eabc), (0x8931_d310, 0x3c, 0x017b_e90e_e876_cc4c), (0x8931_d67e, 0x16, 0xfd1a_7860_64bb_4faf), (0x8931_dc60, 0x812, 0xe031_95fe_02cc_ef2c), (0x8931_5cb0, 0x8c, 0x5ead_4ca6_f0a4_fafe), (0x8931_5e10, 0x4, 0x2b40_267e_688d_316d), (0x8932_7f00, 0x42, 0x1859_03d4_259c_7b51)],
    },
    Entry {
        pc: 0x8931_f4f0,
        code: &[(0x8931_f4f0, 0x84, 0x38a4_5960_de1b_b86b), (0x8931_f610, 0x4, 0x979b_1926_a2be_3db3), (0x8931_d800, 0x3c, 0xd0a6_c757_e4d8_303d), (0x8931_d944, 0x4, 0x1ce1_9345_9066_b31c), (0x8931_05d0, 0x6, 0x4c93_e3cb_feff_3d51), (0x8931_07c4, 0x4, 0x9f12_d66a_e1e1_32ba), (0x8952_fedc, 0x5e, 0x96f1_a75d_8162_add1), (0x8931_5cb0, 0x8c, 0x5ead_4ca6_f0a4_fafe), (0x8931_5e10, 0x4, 0x2b40_267e_688d_316d), (0x8932_7f00, 0x42, 0x1859_03d4_259c_7b51)],
    },
    Entry {
        pc: 0x8931_f580,
        code: &[(0x8931_f580, 0x84, 0x933b_c502_c0a6_896e), (0x8931_f610, 0x4, 0x979b_1926_a2be_3db3), (0x8931_d840, 0x86, 0x1424_a286_9cd5_b7d7), (0x8931_5cb0, 0x8c, 0x5ead_4ca6_f0a4_fafe), (0x8931_5e10, 0x4, 0x2b40_267e_688d_316d), (0x8932_7f00, 0x42, 0x1859_03d4_259c_7b51)],
    },
    Entry {
        pc: 0x8931_d170,
        code: &[(0x8931_d170, 0xbe, 0x8f34_30cf_31f3_b668), (0x8931_d274, 0x4, 0xc5bf_bb7f_e1ec_ba82), (0x8932_3200, 0x3c, 0x4b3e_a295_dcc9_6f5b)],
    },
    Entry {
        pc: 0x8931_d230,
        code: &[(0x8931_d230, 0xbe, 0x08aa_ba6b_3904_6463), (0x8931_d458, 0x4, 0xc5bf_bb7f_e1ec_ba82), (0x8932_3200, 0x3c, 0x4b3e_a295_dcc9_6f5b)],
    },
    Entry {
        pc: 0x8952_fedc,
        code: &[(0x8952_fedc, 0x5e, 0x96f1_a75d_8162_add1)],
    },
    Entry {
        pc: 0x8931_ef70,
        code: &[(0x8931_ef70, 0x30, 0x2271_a9f7_7539_b09d), (0x8931_d170, 0xbe, 0x8f34_30cf_31f3_b668), (0x8931_d274, 0x4, 0xc5bf_bb7f_e1ec_ba82), (0x8931_d230, 0xbe, 0x08aa_ba6b_3904_6463), (0x8931_d458, 0x4, 0xc5bf_bb7f_e1ec_ba82), (0x8932_3200, 0x3c, 0x4b3e_a295_dcc9_6f5b)],
    },
    Entry {
        pc: 0x8952_fd8e,
        code: &[(0x8952_fd8e, 0x28, 0xefc3_ceae_122b_6f64)],
    },
    Entry {
        pc: 0x8805_d67a,
        code: &[(0x8805_d67a, 0x28, 0xefc3_ceae_122b_6f64)],
    },
    Entry {
        pc: 0x894a_f3a0,
        code: &[(0x894a_f3a0, 0x20, 0x77f5_5b15_2fd1_2326), (0x894a_f5d8, 0x4, 0x5746_b874_88b9_246f)],
    },
];

/// The clock moves on by this share of the steps.
const COST: u64 = 4;
/// At most so many cycles in one go, a quarter of a frame of sound. Interrupts wait for the end of a routine, and
/// the audio interrupt must not be late: the effects chip runs on zeros when it is, which is a click.
const LONGEST: u64 = 1_360;

/// The places, for the JIT to stop at.
pub(crate) const PCS: [u32; ROUTINES.len()] = {
    let mut all = [0; ROUTINES.len()];
    let mut i = 0;
    while i < all.len() {
        all[i] = ROUTINES[i].pc;
        i += 1;
    }
    all
};

/// Which of [`SLOTS`] is for `pc`. The factor is one that gives each of [`PCS`] its own.
const fn slot(pc: u32) -> usize {
    (pc.wrapping_mul(0x8530_34d9) >> 24) as usize
}

/// The numbers of the routines by [`slot`]; 255 for none.
static SLOTS: [u8; 256] = {
    let mut slots = [255; 256];
    let mut i = 0;
    while i < PCS.len() {
        assert!(slots[slot(PCS[i])] == 255, "two places have one slot: choose another factor");
        slots[slot(PCS[i])] = i as u8;
        i += 1;
    }
    slots
};

/// Which routines may be used: those whose code is in memory.
#[derive(Clone, Copy, Default, Debug)]
pub(crate) struct Known(Option<[bool; ROUTINES.len()]>);

impl Known {
    /// Code changed: look again.
    pub(crate) fn forget(&mut self) {
        self.0 = None;
    }

    /// Do the work that starts at the CPU's PC, if there is a routine for it and it does anything. Returns the
    /// cycles it is to take.
    #[inline]
    pub(crate) fn run(&mut self, cpu: &mut Cpu, ram: &mut impl Ram) -> Option<u64> {
        let i = usize::from(SLOTS[slot(cpu.pc)]);
        if PCS.get(i) != Some(&cpu.pc) {
            return None;
        }
        if !self.0.get_or_insert_with(|| ROUTINES.each_ref().map(|e| is_code(e, ram)))[i] {
            return None;
        }
        // Single precision, one word a move, and denormals are zero, as the voices run.
        if cpu.fpscr & 0x001c_0000 != 0x0004_0000 {
            return None;
        }
        let _flush = sh4_jit::HwDnGuard::enter(true);
        let done = work(i, cpu, ram)?;
        cpu.pc = done.pc;
        cpu.retired += done.steps;
        Some((done.steps / COST).clamp(1, LONGEST))
    }
}

/// The routine at place `i` of [`ROUTINES`].
#[inline]
fn work(i: usize, cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    match i {
        0 => mix(cpu, ram),
        1 => supersaw(cpu, ram),
        2 => join_bands(cpu, ram),
        3 => two_grains(cpu, ram),
        4 => bands::<true>(cpu, ram),
        5 => bands::<false>(cpu, ram),
        6 => limiter(cpu, ram),
        7 => partials(cpu, ram),
        8 => comb(cpu, ram),
        9 => lofi(cpu, ram),
        10 => ticks(cpu, ram),
        11 => from_effects(cpu, ram),
        12 => to_whole(cpu, ram),
        13 => sends(cpu, ram),
        14 => cross(cpu, ram),
        15 => shaped(cpu, ram),
        16 => peaks(cpu, ram),
        17 => clear(cpu, ram),
        18 => feedback_lines(cpu, ram),
        19 => echo(cpu, ram),
        20 => short_line(cpu, ram),
        21 => shifter(cpu, ram),
        22 => pulse(cpu, ram),
        23 => bent(cpu, ram),
        24 => svf::<0>(cpu, ram),
        25 => svf::<1>(cpu, ram),
        26 => svf::<2>(cpu, ram),
        27 => svf::<3>(cpu, ram),
        28 => svf::<4>(cpu, ram),
        29 => svf_two(cpu, ram),
        30 => gate(cpu, ram),
        31 => moving_delay(cpu, ram),
        32 => swell(cpu, ram),
        33 => ladder(cpu, ram),
        34 => ladder_stereo(cpu, ram),
        35 => shaper(cpu, ram),
        36 => picture(cpu, ram),
        37 => letter_on_paper(cpu, ram),
        38 => letter_alone(cpu, ram),
        39 => matrix_row(cpu, ram),
        40 => to_display(cpu, ram),
        41 => rectangle(cpu, ram),
        42 => read_on(cpu, ram),
        43 => to_draw_again(cpu, ram),
        44 => one_setting(cpu, ram),
        45 => control_row(cpu, ram),
        46 => sources(cpu, ram),
        47 => destination(cpu, ram),
        48 => control_sum(cpu, ram),
        49 => copy(cpu, ram),
        50 => in_list(cpu, ram),
        51 => character(cpu, ram),
        52 => level_line(cpu, ram),
        53 => upright_line(cpu, ram),
        54 => color::<0>(cpu, ram),
        55 => color::<1>(cpu, ram),
        56 => fill(cpu, ram),
        57 => both_colors(cpu, ram),
        58 => blocks(cpu, ram, 0x8952_fdb6),
        59 => blocks(cpu, ram, 0x8805_d6a2),
        60 => pause(cpu, ram),
        _ => None,
    }
}

fn is_code(entry: &Entry, ram: &mut impl Ram) -> bool {
    entry.code.iter().all(|&(at, len, sum)| {
        let next = |h: u64, b: [u8; 1]| (h ^ u64::from(b[0])).wrapping_mul(0x0000_0100_0000_01b3);
        (at..at + len).try_fold(0xcbf2_9ce4_8422_2325, |h, at| Some(next(h, ram.load(at)?))) == Some(sum)
    })
}

/// `a * b + c` as FMAC has it.
#[inline(always)]
fn fma(a: f32, b: f32, c: f32) -> f32 {
    #[cfg(target_arch = "aarch64")]
    return a.mul_add(b, c);
    #[cfg(not(target_arch = "aarch64"))]
    return (f64::from(a) * f64::from(b) + f64::from(c)) as f32;
}

/// The dot product as FIPR has it.
#[inline(always)]
fn dot(a: [f32; 4], b: [f32; 4]) -> f32 {
    a.iter().zip(b).fold(0f64, |s, (a, b)| s + f64::from(*a) * f64::from(b)) as f32
}

/// A shift as SHAD has it: left, or right for a negative count.
#[inline(always)]
fn shad(x: i32, by: i32) -> i32 {
    if by >= 0 {
        x << (by & 31)
    } else if by & 31 == 0 {
        x >> 31
    } else {
        x >> (32 - (by & 31))
    }
}

/// A piece of the OS's memory, copied out to work on.
struct Part<const N: usize> {
    at: u32,
    bytes: [u8; N],
}

impl<const N: usize> Part<N> {
    #[inline]
    fn load(ram: &mut impl Ram, at: u32) -> Option<Self> {
        Some(Self { at, bytes: ram.load(at)? })
    }
    #[inline]
    fn store(&self, ram: &mut impl Ram) {
        ram.store(self.at, &self.bytes);
    }
    #[inline(always)]
    fn i(&self, o: usize) -> i32 {
        i32::from_le_bytes(self.bytes[o..o + 4].try_into().expect("four bytes"))
    }
    #[inline(always)]
    fn h(&self, o: usize) -> i32 {
        i32::from(i16::from_le_bytes(self.bytes[o..o + 2].try_into().expect("two bytes")))
    }
    #[inline(always)]
    fn f(&self, o: usize) -> f32 {
        f32::from_bits(self.i(o).cast_unsigned())
    }
    #[inline(always)]
    fn set(&mut self, o: usize, v: i32) {
        self.bytes[o..o + 4].copy_from_slice(&v.to_le_bytes());
    }
    /// Set 16 bits, the low ones of `v`.
    #[inline(always)]
    fn set_h(&mut self, o: usize, v: i32) {
        self.bytes[o..o + 2].copy_from_slice(&(v as i16).to_le_bytes());
    }
    #[inline(always)]
    fn put(&mut self, o: usize, v: f32) {
        self.set(o, v.to_bits().cast_signed());
    }
    #[inline(always)]
    fn floats<const M: usize>(&self, o: usize) -> [f32; M] {
        std::array::from_fn(|i| self.f(o + 4 * i))
    }
    #[inline(always)]
    fn put_all(&mut self, o: usize, v: &[f32]) {
        for (i, v) in v.iter().enumerate() {
            self.put(o + 4 * i, *v);
        }
    }
}

/// One band of the VariPhrase player that has no pieces: six sines a channel, whose frequencies and levels the
/// sample holds, 64 places between two of its rows. Two values come out for each position. `r8` the oscillator, `r9`
/// the band before this one, `r10` the positions of that one, `r11` where the values go, `r12` how many positions,
/// `r13` the six middle frequencies.
fn partials(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const N: usize = 6;
    /// Bytes from the values of the left channel to those of the right one.
    const RIGHT: u32 = 0x1c8;
    let n = cpu.r[12] as usize;
    if n == 0 || n > 8 {
        return None;
    }
    let osc = Part::<0x38>::load(ram, cpu.r[8])?;
    let at = cpu.r[9].wrapping_add(0x88);
    let mut s = Part::<0x88>::load(ram, at)?;
    let middle = Part::<{ 4 * N }>::load(ram, cpu.r[13])?;
    let wave = Part::<0x400>::load(ram, 0x8950_ddd0)?;
    let channels = 1 + usize::from(osc.bytes[0] & 0x40 != 0);
    let (speed, on) = (i64::from(osc.i(0x30)), osc.i(0x34) >= 0);
    let (rows, less) = (s.i(0).cast_unsigned(), s.i(4) & 31);
    let mut from = cpu.r[10].wrapping_sub(0x40);
    // Where a channel's cells are, and its phases.
    let places = [(0x10, 0x40), (0x4c, 0x7c)];
    let mut out = [[0u8; 64]; 2];
    let mut fresh = 0;
    for k in 0..n {
        let place = Part::<4>::load(ram, from)?.i(0).cast_unsigned() >> less;
        let part = (place & 63) as f32 * (1.0 / 64.0);
        let row = (place >> 6).cast_signed();
        if row != s.i(0xc) {
            // A cell holds a value and the way to the next row's.
            s.set(0xc, row);
            fresh += 1;
            let size = 4 * N as u32 * channels as u32;
            let row = rows.wrapping_add(row.cast_unsigned().wrapping_mul(size)).wrapping_add(if on { size } else { 0 });
            let mut new = [0u8; 8 * N];
            ram.load_some(row, &mut new[..size as usize])?;
            for c in 0..channels {
                for i in 0..2 * N {
                    let b = 2 * (channels * i + c);
                    let new = u32::from(u16::from_le_bytes([new[b], new[b + 1]]));
                    let cell = s.i(places[c].0 + 4 * i).cast_unsigned();
                    let old = cell >> 16;
                    let (value, way) = if on {
                        let value = (cell & 0xffff).wrapping_add(old);
                        (value, new.wrapping_sub(value))
                    } else {
                        (new, old.wrapping_sub(new))
                    };
                    s.set(places[c].0 + 4 * i, (value << 16 | way & 0xffff).cast_signed());
                }
            }
        }
        for c in 0..channels {
            let (cells, phases) = places[c];
            let mut sum = [0f32; 2];
            for i in 0..N {
                let way = s.h(cells + 8 * i);
                let step = (i64::from(way.wrapping_add(middle.i(4 * i))) * speed >> 32) as i32;
                let first = s.h(phases + 2 * i).wrapping_add(step);
                let second = first.wrapping_add(step);
                s.bytes[phases + 2 * i..phases + 2 * i + 2].copy_from_slice(&(second as u16).to_le_bytes());
                let level = s.i(cells + 8 * i + 4);
                let level = fma(f32::from(level as i16), part, (level >> 16) as f32);
                sum[0] = fma(wave.f(4 * (first as u16 >> 8) as usize), level, sum[0]);
                sum[1] = fma(wave.f(4 * (second as u16 >> 8) as usize), level, sum[1]);
            }
            for (j, v) in sum.iter().enumerate() {
                out[c][8 * k + 4 * j..8 * k + 4 * j + 4].copy_from_slice(&v.to_le_bytes());
            }
        }
        from = from.wrapping_add(s.i(8).cast_unsigned() << 2);
    }
    s.store(ram);
    ram.store_some(cpu.r[11], &out[0][..8 * n]);
    if channels == 2 {
        ram.store_some(cpu.r[11].wrapping_add(RIGHT), &out[1][..8 * n]);
    }
    cpu.r[9] = at;
    cpu.r[10] = from;
    cpu.r[11] = cpu.r[11].wrapping_add(8 * n as u32);
    cpu.r[12] = 0;
    Some(Done { pc: cpu.pr, steps: (10 + n * (30 + 215 * channels) + fresh * (20 + 160 * channels)) as u64 })
}

/// A comb that is tuned: a delay line with two filters in its way, and one beside it, for one channel, on both sides,
/// in place. This is the loop over the frames; the registers hold the state. Delays shorter than the frames of a
/// step stay with the OS's code.
fn comb(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[13] as usize != STEP {
        return None;
    }
    let bank = (cpu.fpscr >> 21 & 1) as usize;
    let size = usize::try_from(cpu.r[12].cast_signed()).ok()?;
    let last = usize::try_from(cpu.r[6].cast_signed()).ok()?;
    let delays = [cpu.r[2] as usize, cpu.r[3] as usize];
    if size < STEP || last >= size || delays.iter().any(|d| *d < STEP || *d > size) {
        return None;
    }
    let mut own = Part::<0x1c>::load(ram, cpu.r[1].wrapping_add(0x34))?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let fade = Part::<4>::load(ram, cpu.r[11])?.f(0);
    let first = if last + 1 >= size { 0 } else { last + 1 };
    // Each line, `STEP` samples from a place on, round its end.
    let lines = [cpu.r[14], cpu.r[9]];
    let mut old = [[[0u8; 4 * STEP]; 2]; 2];
    for (line, old) in lines.iter().zip(&mut old) {
        for (d, old) in delays.iter().zip(old) {
            let from = if first >= *d { first - d } else { first + size - d };
            let (a, b) = old.split_at_mut(4 * STEP.min(size - from));
            ram.load_some(line.wrapping_add(4 * from as u32), a)?;
            if !b.is_empty() {
                ram.load_some(*line, b)?;
            }
        }
    }
    let at = |b: &[u8; 4 * STEP], n: usize| f32::from_le_bytes([b[4 * n], b[4 * n + 1], b[4 * n + 2], b[4 * n + 3]]);
    let fr = &mut cpu.fr[bank];
    let mut f: [f32; 16] = fr.map(f32::from_bits);
    let (low, back, goal, glide) = (1.0 - f[7], 1.0 - f[8], f[14], f[15]);
    let (rise, slow) = (own.f(8), own.f(4));
    let mut level = own.f(0);
    let mut now = 0;
    let mut new = [[0u8; 4 * STEP]; 2];
    for n in 0..STEP {
        if n % 4 == 0 {
            f[4] += rise;
            f[9] = fma(glide, goal - f[9], f[9]);
        }
        let x = frames.f(8 * n) - level;
        level += x * slow;
        let keep = 1.0 - f[5];
        // Both lines: from one delay to the other, a filter that leaves the level alone, and one that dulls.
        let a = at(&old[0][1], n) * f[5] + at(&old[0][now], n) * keep - back * f[13];
        f[12] = f[12] * low + (back * a + f[13]) * f[7];
        f[13] = a;
        let b = at(&old[1][1], n) * f[5] + at(&old[1][now], n) * keep - back * f[11];
        f[10] = f[10] * low + (back * b + f[11]) * f[7];
        f[11] = b;
        let y = f[12] + f[10] * f[4];
        let z = (f[10] * f[6] + (x - y)) * f[4] + f[10];
        new[0][4 * n..4 * n + 4].copy_from_slice(&y.to_le_bytes());
        new[1][4 * n..4 * n + 4].copy_from_slice(&z.to_le_bytes());
        frames.put(8 * n, y * f[9]);
        frames.put(8 * n + 4, y * f[9]);
        f[5] += fade;
        if f[5] > 1.0 {
            f[5] = 1.0;
            own.bytes.copy_within(0x18.., 0x14);
            now = 1;
        }
    }
    own.put(0, level);
    *fr = f.map(f32::to_bits);
    for (line, new) in lines.iter().zip(&new) {
        let (a, b) = new.split_at(4 * STEP.min(size - first));
        ram.store_some(line.wrapping_add(4 * first as u32), a);
        if !b.is_empty() {
            ram.store_some(*line, b);
        }
    }
    own.store(ram);
    frames.store(ram);
    cpu.r[6] = ((last + STEP) % size) as u32;
    if now == 1 {
        cpu.r[2] = cpu.r[3];
    }
    cpu.r[13] = 0;
    Some(Done { pc: 0x8950_0f48, steps: 3330 })
}

/// One channel through a limiter that sees ten samples ahead, on both sides, in place. The OS has another for two
/// channels (894fe67e), which no patch that was tried uses.
/// `r4` the state, `r5` its targets, `r7` the frames.
fn limiter(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    /// Samples from what it sees to what it gives.
    const AHEAD: usize = 10;
    let fixed = Part::<12>::load(ram, 0x894f_e4e0)?;
    let mut s = Part::<0xd8>::load(ram, cpu.r[4])?;
    let targets = Part::<0x18>::load(ram, cpu.r[5])?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let (size, smooth, glide) = (usize::try_from(fixed.h(0)).ok()?, fixed.f(4), fixed.f(8));
    let last = usize::try_from(s.i(4)).ok()?;
    if size < AHEAD + STEP || last >= size {
        return None;
    }
    // Each value on its way to its target.
    let [fall, rise, knee, level] = [(0xd0, 0xc), (0xd4, 0x10), (0xcc, 0x8), (0xa0, 0x14)].map(|(at, to)| {
        let v = fma(glide, targets.f(to) - s.f(at), s.f(at));
        s.put(at, v);
        v
    });
    let above = s.f(0x8c);
    let rest = 1.0 - above;
    // The first sample goes to `first`; the samples given start ten before.
    let first = if last + 1 >= size { 0 } else { last + 1 };
    let from = if first >= AHEAD { first - AHEAD } else { first + size - AHEAD };
    let ring = s.i(8).cast_unsigned();
    let place = |at: usize| ring.wrapping_add(4 * at as u32);
    // The ring's samples before these, and these.
    let mut line = [0u8; 4 * (AHEAD + STEP)];
    let (old, new) = line.split_at_mut(4 * AHEAD);
    let whole = AHEAD.min(size - from);
    ram.load_some(place(from), &mut old[..4 * whole])?;
    if whole < AHEAD {
        ram.load_some(place(0), &mut old[4 * whole..])?;
    }
    for (n, new) in new.chunks_exact_mut(4).enumerate() {
        new.copy_from_slice(&frames.bytes[8 * n..][..4]);
    }
    let whole = STEP.min(size - first);
    ram.store_some(place(first), &new[..4 * whole]);
    if whole < STEP {
        ram.store_some(place(0), &new[4 * whole..]);
    }
    let at = |n: usize| f32::from_le_bytes(line[4 * n..4 * n + 4].try_into().expect("four bytes"));
    let (mut gain, mut soft) = (s.f(0x90), s.f(0x94));
    for n in 0..STEP {
        let loud = at(AHEAD + n).abs();
        let allowed = if loud > knee { fma(rest, knee, loud * above) } else { loud };
        let given = loud * gain;
        let by = if allowed > given { rise } else { fall };
        gain = fma(allowed - given, by, gain);
        soft = fma(gain - soft, smooth, soft);
        let v = at(n) * soft * level;
        frames.put(8 * n, v);
        frames.put(8 * n + 4, v);
    }
    s.put(0x90, gain);
    s.put(0x94, soft);
    s.set(4, ((last + STEP) % size) as i32);
    s.store(ram);
    frames.store(ram);
    Some(Done { pc: cpu.pr, steps: 1363 })
}

/// One channel made coarse, on both sides, in place: through a filter, kept for some samples, in few steps, through
/// a second filter, and mixed with what came in. `r4` the state, `r7` the frames.
fn lofi(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const UNIT: f32 = 1.0 / 32768.0;
    let mut s = Part::<0xcc>::load(ram, cpu.r[4])?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let keep = i32::from(s.bytes[1].cast_signed());
    let [mut open, mut wet]: [f32; 2] = s.floats(0xbc);
    let steps = [(s.f(0xa4) - open) * s.f(0xc4), (s.f(0xa8) - wet) * s.f(0xc8)];
    let [first, coarse, fine]: [f32; 3] = s.floats(0x94);
    let [mut b1, mut l1, mut b2, mut l2, mut b3, mut l3]: [f32; 6] = s.floats(0x1c);
    let mut kept = 0.0;
    for n in 0..STEP {
        // The OS's loop does four samples at once, and all four have the number of the first.
        if n % 4 == 0 {
            open += steps[0];
            wet += steps[1];
        }
        let x = frames.f(8 * n);
        l1 = fma(first, b1, l1);
        b1 = fma(first, x - l1 - b1, b1);
        l2 = fma(first, b2, l2);
        b2 = fma(first, l1 - l2 - b2, b2);
        if keep & (n as i32 & !3) == 0 {
            kept = l2;
        }
        let step = whole(kept * fine * UNIT) as f32;
        l3 = fma(open, b3, l3);
        b3 = fma(open, step * coarse * 32768.0 - l3 - b3, b3);
        let y = fma(wet, l3, (1.0 - wet) * x);
        frames.put(8 * n, y);
        frames.put(8 * n + 4, y);
    }
    s.put_all(0xbc, &[open, wet]);
    s.put_all(0x1c, &[b1, l1, b2, l2, b3, l3]);
    s.store(ram);
    frames.store(ram);
    Some(Done { pc: cpu.pr, steps: 1389 })
}

/// A number without its fraction as FTRC has it.
#[inline(always)]
fn whole(x: f32) -> i32 {
    if x.is_nan() { i32::MIN } else { x as i32 }
}

/// The last stage: a voice's stereo frames onto four stereo buses, each gain on its way to its target. The second
/// bus gets the mean of left and right. `r4` the gains, `r5` the frames, `r6` the buses.
fn mix(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const GLIDE: f32 = f32::from_bits(0x3a75_c28f);
    const SHARE: f32 = f32::from_bits(0x3cfc_0fc0);
    let mut s = Part::<0x90>::load(ram, cpu.r[4])?;
    let input = Part::<{ STEP * 8 }>::load(ram, cpu.r[5])?;
    let mut out = Part::<{ STEP * 32 }>::load(ram, cpu.r[6])?;
    // The gain of the voice itself has a least time for its way, in 0x58.
    let mut gain: [f32; 2] = s.floats(0x68);
    let (least, target): ([f32; 2], [f32; 2]) = (s.floats(0x58), s.floats(0x60));
    let step: [f32; 2] = std::array::from_fn(|i| {
        let way = target[i] - gain[i];
        if (least[i] * 32.0).abs() > way.abs() { way * SHARE } else { least[i] }
    });
    // In memory the second bus comes third.
    let mut g: [f32; 8] = s.floats(0x70);
    let targets: [f32; 8] = s.floats(0x20);
    let steps: [f32; 8] = std::array::from_fn(|i| (targets[i] - g[i]) * GLIDE);
    for i in 0..STEP {
        let (l, r) = (input.f(8 * i) * gain[0], input.f(8 * i + 4) * gain[1]);
        gain[0] += step[0];
        gain[1] += step[1];
        let both = (l + r) * 0.5;
        // The buses' order.
        let from = [l, r, both, both, l, r, l, r];
        let by = [g[0], g[1], g[4], g[5], g[2], g[3], g[6], g[7]];
        let mut row: [f32; 8] = out.floats(32 * i);
        for k in 0..8 {
            row[k] = fma(from[k], by[k], row[k]);
        }
        out.put_all(32 * i, &row);
        for k in 0..8 {
            g[k] += steps[k];
        }
    }
    s.put_all(0x68, &gain);
    s.put_all(0x70, &g);
    s.store(ram);
    out.store(ram);
    Some(Done { pc: cpu.pr, steps: 1592 })
}

/// The supersaw: seven triangles with a movable peak, detuned. `r4` the stereo output, `r5` the oscillator, `r6`
/// a bit for each frame in which the other oscillator starts it anew.
fn supersaw(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const FROM: u32 = 0x70;
    const FIFTH: f32 = f32::from_bits(0x3e4c_cccd);
    /// The phases after a start.
    const START: [u32; 8] = [0, 0x3dcc_cccd, 0x3e4c_cccd, 0x3e99_9999, 0x3ecc_cccd, 0x3f00_0000, 0x3f19_9999, 0];
    let mut s = Part::<0x130>::load(ram, cpu.r[5].wrapping_add(FROM))?;
    // Offsets as in the oscillator.
    let o = |at: usize| at - FROM as usize;
    let pitch = s.f(o(0x70)) * f32::from_bits(0x3c23_77ed);
    let detune = s.f(o(0x17c)) * pitch;
    let (near, far) = (detune * f32::from_bits(0x404c_cccd), detune * f32::from_bits(0x40b3_3333));
    // The eighth is not heard.
    let step = [pitch, pitch + detune, pitch - detune, pitch + near, pitch - near, pitch + far, pitch - far, 0.0];
    let width = s.f(o(0xf4));
    let rest = 1.0 - width;
    let side = s.f(o(0x184));
    let level = (1.0 - side * f32::from_bits(0x400c_cccd)) * 4.0;
    let (target, mut gain) = (s.f(o(0x80)), s.f(o(0x84)));
    let (mut offset, decay) = (s.f(o(0x104)), s.f(o(0xfc)));
    let mut phase = [0f32; 8];
    phase[0] = s.f(o(0x100));
    phase[1..7].copy_from_slice(&s.floats::<6>(o(0x188)));
    let mut out = Part::<{ STEP * 8 }> { at: cpu.r[4], bytes: [0; STEP * 8] };
    let mut turns = 0u32;
    for i in 0..STEP {
        if cpu.r[6] >> i & 1 != 0 {
            phase = START.map(f32::from_bits);
        }
        let mut wave = [0f32; 8];
        for k in 0..8 {
            let up = width > phase[k];
            let (a, b) = if up { (phase[k], width) } else { (1.0 - phase[k], rest) };
            wave[k] = fma(a / b, 2.0, -1.0);
        }
        for k in 0..8 {
            let next = phase[k] + step[k];
            let back = next + -1.0;
            phase[k] = if 1.0 > next { next } else { back };
            if k == 0 {
                turns |= u32::from(1.0 <= next) << i;
            }
        }
        let sides = wave[1] + wave[2] + wave[3] + wave[4] + wave[5] + wave[6];
        let sum = fma(sides, side, wave[0] * FIFTH);
        let x = fma(sum, level, offset) * gain * f32::from_bits(0x4f00_0000);
        out.put(8 * i, x);
        out.put(8 * i + 4, x);
        offset *= decay;
        gain = fma(target - gain, 0.03125, gain);
    }
    s.put(o(0x100), phase[0]);
    s.put_all(o(0x188), &phase[1..7]);
    s.put(o(0x84), gain);
    s.put(o(0x104), offset);
    s.put(o(0x17c), fma(s.f(o(0x178)) - s.f(o(0x17c)), FIFTH, s.f(o(0x17c))));
    s.put(o(0x184), fma(s.f(o(0x180)) - s.f(o(0x184)), FIFTH, s.f(o(0x184))));
    s.store(ram);
    out.store(ram);
    cpu.r[0] = turns;
    Some(Done { pc: cpu.pr, steps: 5507 })
}

/// What [`two_grains`] works on: the oscillator with its parts after it.
type Solo = Part<{ GRAINS + 0x64 }>;

/// Offset of the two grains in the oscillator.
const GRAINS: usize = PCM as usize + 0x3c;

/// A piece goes on for ever.
const HELD: i32 = 0x7e00;

/// The next piece of the sample (of a voice: one of its periods), forwards: its length, and how many periods it has.
/// Returns how often it is played.
fn next_piece(s: &mut Solo, ram: &mut impl Ram) -> Option<i32> {
    const P: usize = PCM as usize;
    let mut at = s.i(P + 0x1c).cast_unsigned();
    let (len, kind) = lengths(ram, &mut at)?;
    let from = s.i(P + 0x24);
    let to = from.wrapping_add(len);
    s.set(P + 0x1c, at.cast_signed());
    s.set_h(P + 0xa, kind);
    s.set(P + 0x2c, len);
    s.set(P + 0x20, from);
    s.set(P + 0x24, to);
    if to > s.i(0x1c) {
        s.set_h(P + 8, HELD);
        s.set(P + 0x30, len);
        return Some(HELD);
    }
    let times = (kind & 0x1f8) << 6;
    s.set_h(P + 8, times);
    if s.bytes[3] & 0x80 != 0 {
        s.set(P + 0x30, lengths(ram, &mut at)?.0);
    }
    Some(times)
}

/// A length from the list at `at`, which goes on while an entry is full, and the kind of its last entry.
fn lengths(ram: &mut impl Ram, at: &mut u32) -> Option<(i32, i32)> {
    let mut sum = 0i32;
    for _ in 0..64 {
        let b: [u8; 4] = ram.load(*at)?;
        let len = i32::from(u16::from_le_bytes([b[0], b[1]]));
        *at = at.wrapping_add(4);
        sum += len;
        if len != 0xffff {
            return Some((sum, i32::from(i16::from_le_bytes([b[2], b[3]]))));
        }
    }
    None
}

/// The piece before, as [`next_piece`].
fn last_piece(s: &mut Solo, ram: &mut impl Ram) -> Option<i32> {
    const P: usize = PCM as usize;
    let mut at = s.i(P + 0x1c).cast_unsigned();
    let mut entry = |at: u32| -> Option<(i32, i32)> {
        let b: [u8; 4] = ram.load(at)?;
        Some((i32::from(u16::from_le_bytes([b[0], b[1]])), i32::from(i16::from_le_bytes([b[2], b[3]]))))
    };
    let mut rest = 64;
    let (len, kind) = loop {
        let e = entry(at.wrapping_sub(8))?;
        at = at.wrapping_sub(4);
        rest -= 1;
        if e.0 != 0xffff {
            break e;
        }
        if rest == 0 {
            return None;
        }
    };
    s.set(P + 0x1c, at.cast_signed());
    let mut sum = len;
    let mut before = at.wrapping_sub(8);
    while entry(before)?.0 == 0xffff {
        sum += 0xffff;
        before = before.wrapping_sub(4);
        rest -= 1;
        if rest <= 0 {
            return None;
        }
    }
    let end = s.i(P + 0x20);
    let after = s.i(P + 0x2c);
    s.set(P + 0x2c, sum);
    s.set(P + 0x30, after);
    let from = end.wrapping_sub(sum);
    s.set(P + 0x24, if from < 0 { sum } else { end });
    s.set(P + 0x20, from.max(0));
    s.set_h(P + 0xa, kind);
    let times = (kind & 0x1f8) << 6;
    s.set_h(P + 8, times);
    Some(times)
}

/// Whether the piece is played once more, which takes from what it has.
fn once_more(s: &mut Solo) -> bool {
    const P: usize = PCM as usize;
    let left = s.h(P + 8);
    if left <= 0 {
        return false;
    }
    if left == HELD {
        return true;
    }
    let pitch = s.i(0x30) as f32 * 0.0625;
    let speed = s.i(0x34) as f32 * f32::from_bits(0x3300_0000);
    let line = if 1.0 > pitch { pitch * -2.0 + 3.0 } else { pitch * -0.5 + 1.5 };
    let line = if 0.0 > line { 0.0 } else { line };
    let speed = if 0.0 > speed { -speed } else { speed };
    let cost = (whole(line * speed * f32::from_bits(0x4e00_0000)).cast_unsigned() >> 16).cast_signed();
    let cost = if 0x800 > cost { (2 * cost - 0x800).max(0) } else { cost };
    if left < cost {
        return false;
    }
    s.set_h(P + 8, left - cost);
    true
}

/// Move the place in the piece for one frame, on to other pieces if it comes to its end. The frame's time is set.
fn place(s: &mut Solo, ram: &mut impl Ram, back: bool) -> Option<()> {
    const P: usize = PCM as usize;
    // The place after a jump from one end of the piece to the other.
    let wrap = |mut at: i32, edge: i32, mut by: i32, over: &dyn Fn(i32) -> bool| {
        at = at.wrapping_sub(edge);
        for _ in 0..64 {
            at = at.wrapping_add(by);
            by = by.wrapping_sub(edge);
            if !over(at) {
                return Some(at);
            }
        }
        None
    };
    let time = s.i(0x38);
    let step = s.i(0x30);
    let mut at = s.i(P + 0x28).wrapping_add(if back { step.wrapping_neg() } else { step });
    let (from, to) = (s.i(P + 0x20), s.i(P + 0x24));
    if back {
        if from > at {
            let low = if s.bytes[3] & 8 != 0 { 0 } else { s.i(0x18) };
            if time >= from && once_more(s) || low >= from {
                at = wrap(at, from, to, &|at| from >= at)?;
            } else {
                for n in 0.. {
                    if n == 64 {
                        return None;
                    }
                    if last_piece(s, ram)? <= 0 || s.i(P + 0x20) <= time {
                        break;
                    }
                    at = at.wrapping_add(s.i(P + 0x20)).wrapping_sub(s.i(P + 0x24));
                }
            }
        }
    } else if at >= to {
        if to > time && once_more(s) || to >= s.i(0x1c) {
            at = wrap(at, to, from, &|at| at >= to)?;
        } else {
            for n in 0.. {
                if n == 64 {
                    return None;
                }
                if next_piece(s, ram)? <= 0 || time < s.i(P + 0x24) {
                    break;
                }
                at = at.wrapping_add(s.i(P + 0x24)).wrapping_sub(s.i(P + 0x20));
            }
        }
    }
    s.set(P + 0x28, at);
    Some(())
}

/// How long the grains are from here on, how fast they are read, and how they fade: once for each grain.
fn grain_shape(s: &mut Solo) {
    const G: usize = GRAINS;
    const P: usize = PCM as usize;
    const LEAST: f32 = f32::from_bits(0x34ff_ffff);
    let at_least = |x: f32, least: f32| if least > x { least } else { x };
    let mut period = at_least(s.i(P + 0x2c) as f32, 160.0);
    let mut other = at_least(s.i(P + 0x30) as f32, 160.0);
    let mut mix = 0.0;
    if s.bytes[3] & 0x80 != 0 {
        // From this period to the next one by and by.
        let (time, from) = (s.i(0x38), s.i(P + 0x20));
        if time > s.i(P + 0x24) {
            mix = 1.0;
            period = other;
        } else if time > from {
            other -= period;
            mix = time.wrapping_sub(from) as f32 / period;
            period = fma(mix, other, period);
        }
    }
    s.put(G + 0x34, mix);
    let pitch = at_least(s.f(0x98), LEAST);
    let mut formant = at_least(s.f(0x74), LEAST);
    let mut rate = s.i(G) as f32 * pitch * f32::from_bits(0x3b80_0000);
    let kind = s.h(P + 0xa);
    let mut every;
    if kind & 4 != 0 && rate == 0.0 {
        every = f32::from_bits(0x44c8_745d) / pitch;
        rate = period / every;
    } else {
        if kind & 4 == 0 {
            if rate == 0.0 || kind & 1 == 0 {
                rate = 1.0;
            }
            if kind & 2 == 0 {
                formant = 1.0;
            }
            rate *= formant;
            formant = rate;
        }
        every = period / rate;
    }
    let most = f32::from_bits(0x48ff_ffe0);
    if every > most {
        every = most;
    }
    s.put(G + 0x28, formant);
    s.set(G + 4, whole(every * 256.0));
    let step = rate * 16.0;
    s.set(0x30, whole(if 16.0 > step { 16.0 } else { step }));
    let mut len = period / formant;
    let mut start = 0;
    if len > every {
        start = whole(period - formant * every);
        len = every;
    }
    s.set(G + 8, start);
    s.put(G + 0x40, 8.0 / len);
    if kind & 4 != 0 {
        let slow = 16.0 / every;
        s.put(G + 0x24, if slow > 0.5 { 0.5 } else { slow });
    }
}

/// Where a sample that goes backwards stops next, if it has come to a stop, `0x2c`, and has nothing to do there but to
/// stay: the end of its last piece; and whether that is where it would turn round. `None` where the OS has to find another piece, or turn round.
fn stays(s: &Solo, ram: &mut impl Ram, time: i32) -> Option<(i32, bool)> {
    let stop = s.i(0x2c);
    let piece = s.i(0x6c).cast_unsigned();
    let first = Part::<4>::load(ram, piece.wrapping_add(4))?.i(0);
    let turn = Part::<8>::load(ram, piece.wrapping_add(0x21c))?;
    let (kind, turn) = (turn.h(2), turn.i(4));
    let flags = s.bytes[3];
    if first == stop && flags & 0x28 != 0 || turn == stop && flags & 8 == 0 && s.bytes[0] & 1 != 0 {
        return None;
    }
    let mut next = s.i(0x24);
    if next == stop {
        // With no piece before this one, and nothing that changes the flags.
        let plain = match s.bytes[5] {
            1 => s.bytes[2] & 1 == 0 && flags & 9 == 0,
            2 | 3 => s.bytes[2] & 5 != 5,
            _ => true,
        };
        if !plain || s.h(0xc) > 0 {
            return None;
        }
    }
    if (flags & 8 != 0 || time > first) && first > next {
        next = first;
    }
    if flags & 8 == 0 && kind > 0 && (s.bytes[0] & 1 != 0 || time > turn) && turn > next {
        next = turn;
    }
    Some((next, turn == stop && flags & 8 == 0))
}

/// A sample whose pitch and time go apart by two overlapping grains, one frame after the other. `r8` the
/// oscillator, `r9` and `r10` its parts, `r11` the output, `r12` the frames that are left. The OS does the frames in
/// which the sample comes to a mark, its end or a loop.
fn two_grains(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if ram.load::<1>(cpu.r[8])?[0] & 0x40 != 0 { grains::<2>(cpu, ram) } else { grains::<1>(cpu, ram) }
}

fn grains<const C: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const SIXTEENTH: f32 = 0.0625;
    const G: usize = GRAINS;
    const P: usize = PCM as usize;
    let osc = cpu.r[8];
    let frames = cpu.r[12] as usize;
    if frames == 0 || frames > STEP || cpu.r[9] != osc.wrapping_add(PCM) || cpu.r[10] != osc.wrapping_add(G as u32) {
        return None;
    }
    let mut s = Solo::load(ram, osc)?;
    let mut out = [0u8; STEP * 8];
    let mut done = 0;
    let speed = s.i(0x34) >> 1;
    let base = s.i(P).cast_unsigned();
    let end = s.i(G + 0x20);
    // Between two samples, for each channel.
    let read = |ram: &mut _, at: i32, part: f32| -> Option<[f32; C]> {
        let mut b = [0u8; 8];
        load_few(ram, base.wrapping_add((at * 2 * C as i32).cast_unsigned()), &mut b[..4 * C])?;
        let x = |i: usize| f32::from(i16::from_le_bytes([b[2 * i], b[2 * i + 1]]));
        Some(std::array::from_fn(|c| fma(part, x(C + c) - x(c), x(c))))
    };
    while done < frames {
        let low = s.i(0x3c).wrapping_add(speed);
        let mut time = s.i(0x38).wrapping_add(low >> 20);
        let mut part = low & 0xf_ffff;
        let back = if speed > 0 {
            let over = time >= s.i(0x1c);
            if over {
                if s.bytes[0] & 0x88 == 8 {
                    break;
                }
                (time, part) = (s.i(0x1c), 0);
            }
            if time >= s.i(0x2c) {
                break;
            }
            // The next mark counts only if it comes before the end.
            let mark = s.i(P + 0x10);
            if time >= mark {
                let more = Part::<2>::load(ram, s.i(P + 0x18).cast_unsigned())?.h(0);
                if s.i(0x1c) > mark.wrapping_add(more) {
                    break;
                }
            }
            if over {
                s.bytes[4] = 1;
            }
            false
        } else if speed < 0 {
            let least = if s.bytes[3] & 8 != 0 { 0 } else { s.i(0x18) };
            let over = least >= time;
            if over {
                if s.bytes[0] & 0x88 == 8 {
                    break;
                }
                (time, part) = (least, 0);
            }
            if s.i(0x2c) >= time {
                let Some((next, turned)) = stays(&s, ram, time) else {
                    break;
                };
                // The OS compares the mark with the next stop here, not with the time.
                if s.i(P + 0xc) > next {
                    break;
                }
                if s.i(0x24) == s.i(0x2c) {
                    s.bytes[4] = 0xff;
                }
                if turned {
                    s.bytes[3] &= !0x10;
                    s.put(0x9c, 1.0);
                }
                s.set(0x2c, next);
            } else if s.i(P + 0xc) > time {
                break;
            }
            if over {
                s.bytes[4] = 0xff;
            }
            true
        } else {
            // Time stands still: the place goes to where it is.
            s.i(0x38) < s.i(P + 0x28)
        };
        if speed != 0 {
            s.set(0x38, time);
            s.set(0x3c, part);
        }
        place(&mut s, ram, back)?;
        let grain = s.i(G + 0xc).wrapping_add(0x1000);
        s.set(G + 0xc, grain);
        if grain >= s.i(G + 4) {
            let over = grain.wrapping_sub(s.i(G + 4));
            s.set(G + 0xc, over);
            if s.bytes[4] == 0 {
                grain_shape(&mut s);
                s.bytes[P + 4] ^= 1;
                let k = 4 * usize::from(s.bytes[P + 4] & 1);
                s.set(G + 0x10 + k, over);
                s.put(G + 0x44 + k, over as f32 * f32::from_bits(0x3980_0000) * s.f(G + 0x40));
                s.set(G + 0x18 + k, s.i(P + 0x20).wrapping_add(s.i(G + 8)));
                s.set(G + 0x2c + k, s.i(G + 0x28));
                s.set(G + 0x38 + k, s.i(G + 0x34));
                s.set(P + 0x34 + k, s.i(P + 0x2c));
            }
        }
        let mix = [s.f(G + 0x38), s.f(G + 0x3c)];
        let both = mix[0] + mix[1] > 0.0;
        let rise = s.f(G + 0x40);
        let mut fade = [0f32; 2];
        let mut x = [[0f32; C]; 2];
        for k in 0..2 {
            let at = s.f(G + 0x44 + 4 * k);
            let at = if at > 1.0 { 1.0 } else { at };
            fade[k] = (if 0.5 > at { at } else { -at + 1.0 }) * 2.0;
            s.put(G + 0x44 + 4 * k, at + rise);
            let from = s.i(G + 0x18 + 4 * k).cast_unsigned();
            let gone = s.i(G + 0x10 + 4 * k);
            s.set(G + 0x10 + 4 * k, gone.wrapping_add(0x1000));
            let way = gone as f32 * s.f(G + 0x2c + 4 * k) * f32::from_bits(0x3980_0000);
            let way = fma(SIXTEENTH, (from & 15) as f32, way);
            // As FTRC does, which is what `as` does but for values no sample has.
            let whole = way as i32;
            // At its end the sample stands still.
            let clear = |at: i32, part: f32| if end > at { (at, part) } else { (end, 0.0) };
            let (at, part) = clear(whole.wrapping_add((from >> 4).cast_signed()), way - whole as f32);
            x[k] = read(ram, at, part)?;
            if both {
                let shift = fma(SIXTEENTH, s.i(P + 0x34 + 4 * k) as f32, part);
                let whole = shift as i32;
                let (at, part) = clear(at.wrapping_add(whole), shift - whole as f32);
                let second = read(ram, at, part)?;
                let share = if k == 0 { mix[0] } else { mix[0] + mix[1] - mix[0] };
                for c in 0..C {
                    x[k][c] = fma(share, second[c] - x[k][c], x[k][c]);
                }
            }
        }
        let gain = fma(s.f(0x88), s.f(0x80) - s.f(0x84), s.f(0x84));
        s.put(0x84, gain);
        let (a, b) = (s.f(G + 0x4c), s.f(G + 0x50));
        for c in 0..C {
            // The order in which the OS adds the two differs, and so may the last bit.
            let x = if C == 2 && both {
                fma(fade[0], x[0][c], x[1][c] * fade[1])
            } else {
                fma(fade[1], x[1][c], x[0][c] * fade[0])
            };
            // What is below the lowest pitch goes.
            let [fast, slow]: [f32; 2] = s.floats(G + 0x54 + 8 * c);
            let slow = fma(a, fast, slow);
            let x = x - b * fast - slow;
            s.put(G + 0x58 + 8 * c, slow);
            s.put(G + 0x54 + 8 * c, fma(a, x, fast));
            let x = (x * (gain * 65536.0)).to_le_bytes();
            out[8 * done + 4 * c..8 * done + 4 * c + 4].copy_from_slice(&x);
            if C == 1 {
                out[8 * done + 4..8 * done + 8].copy_from_slice(&x);
            }
        }
        done += 1;
    }
    if done == 0 {
        return None;
    }
    s.store(ram);
    ram.store_some(cpu.r[11], &out[..8 * done]);
    cpu.r[11] = cpu.r[11].wrapping_add(8 * done as u32);
    cpu.r[12] -= done as u32;
    let pc = if cpu.r[12] == 0 { 0x8950_d440 } else { cpu.pc };
    Some(Done { pc, steps: (110 + 60 * C as u64) * done as u64 })
}

#[inline(always)]
fn load_few(ram: &mut impl Ram, at: u32, bytes: &mut [u8]) -> Option<()> {
    ram.load_some(at, bytes)
}

/// The values of [`read_band`] at `places`, in `C` channels of `W` bytes together: the samples from number `low` on,
/// the weights, the places, `low`, the level, and how dull it is.
#[inline(always)]
fn values<const TOP: bool, const C: usize, const W: usize>(
    (bytes, taps, places, low, level, dull): (&[u8], &[u8], &[i32], i32, f32, f32),
    old: &mut [f32; 2],
    y: &mut [[f32; 32]; 2],
) {
    let frames = bytes.as_chunks::<W>().0;
    let sample = |f: &[u8; W], c: usize| f32::from(i16::from_le_bytes([f[2 * c], f[2 * c + 1]]));
    let [left, right] = y;
    for ((at, l), r) in places.iter().zip(left).zip(right) {
        let mut v = [0f32; C];
        if TOP {
            let part = (at & 15) as f32 * 0.0625;
            let Some([a, b]) = frames[((at >> 4) - low) as usize..].first_chunk() else {
                return;
            };
            for c in 0..C {
                v[c] = fma(part, sample(b, c) - sample(a, c), sample(a, c)) * level;
            }
        } else {
            let Some(f) = frames[((at >> 6) - low) as usize..].first_chunk::<6>() else {
                return;
            };
            let Some(t) = taps[(at & 63) as usize * 24..].as_chunks::<4>().0.first_chunk::<6>() else {
                return;
            };
            for c in 0..C {
                let w = |i: usize| f32::from_le_bytes(t[i]);
                let sum = sample(&f[0], c) * w(0);
                let sum = fma(w(1), sample(&f[1], c), sum);
                let sum = fma(w(2), sample(&f[2], c), sum);
                let sum = fma(w(3), sample(&f[3], c), sum);
                let sum = fma(w(4), sample(&f[4], c), sum);
                let sum = fma(w(5), sample(&f[5], c), sum);
                old[c] = (sum * level - old[c]) * dull + old[c];
                v[c] = old[c];
            }
        }
        *l = v[0];
        *r = v[C - 1];
    }
}

/// One of the bands that a VariPhrase sample is kept in, two output samples a frame. `r8` the oscillator, `r9` the
/// band, `r10` the sample's time at each frame, `r11` the output, `r12` the frames that are left.
///
/// `TOP` is the highest band, kept at the sample's full rate, which has a straight line between two samples and no filter. The others have six
/// weights for each place in between, and one filter.
#[inline(always)]
fn read_band<const TOP: bool>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let top = TOP;
    const FRAMES: usize = 16;
    let frames = cpu.r[12] as usize;
    if frames == 0 || frames > FRAMES {
        return None;
    }
    let head: [u8; 1] = ram.load(cpu.r[8])?;
    let stereo = head[0] & 0x40 != 0;
    let channels = if stereo { 2 } else { 1 };
    let speed = Part::<4>::load(ram, cpu.r[8].wrapping_add(0x30))?.i(0);
    let mut s = Part::<0x4c>::load(ram, cpu.r[9])?;
    let level = s.f(0x40);
    let backwards = 0.0 > level;
    let dull = if top { 0.0 } else { Part::<4>::load(ram, cpu.r[8].wrapping_add(0x94))?.f(0) };
    let base = s.i(0).cast_unsigned();
    let (far, feed) = if top { (0x15, 0x13) } else { (s.h(0xe), s.h(0xc)) };
    let step = shad(if backwards { speed.wrapping_neg() } else { speed }, -far) as i16;
    let every = if top { 4 } else { s.i(8).cast_unsigned() << 2 };
    if every as usize * frames > 64 {
        return None;
    }
    let times = Part::<64>::load(ram, cpu.r[10])?;
    let width = 2 * channels;
    // First where the frames read, in whole samples and parts of one, and the sum of the samples they span. Then the
    // samples in one go, then the values: each a loop without a way out, as the host likes it.
    let (bits, reads) = if top { (4, 2) } else { (6, 6) };
    let mut places = [0i32; 2 * FRAMES];
    let (mut low, mut high) = (i32::MAX, i32::MIN);
    let mut done = 0;
    while done < frames {
        let time = times.i(every as usize * done);
        let half = speed >> 1;
        let sum = s.i(0x38).wrapping_add(if backwards { half.wrapping_neg() } else { half });
        let from = s.i(0x34);
        let next = from.wrapping_add(shad(sum, -feed));
        // The OS does the frames in which another piece comes, or the piece turns round.
        let ends = if backwards { s.i(0x14) > time || s.i(0x28) > next } else { time >= s.i(0x18) || next >= s.i(0x2c) };
        if ends {
            break;
        }
        let from = if top { from } else { shad(from, -s.i(4)) };
        let to = from.wrapping_add(i32::from(step));
        let (l, h) = (low.min(from >> bits).min(to >> bits), high.max(from >> bits).max(to >> bits));
        if (i64::from(h) - i64::from(l) + reads) * width as i64 > SPAN as i64 {
            break;
        }
        (low, high) = (l, h);
        places[2 * done] = from;
        places[2 * done + 1] = to;
        s.set(0x34, next);
        s.set(0x38, sum & s.i(0x3c));
        done += 1;
    }
    if done == 0 {
        return None;
    }
    let len = (high - low + reads as i32) as usize * width;
    let mut y = [[0f32; 2 * FRAMES]; 2];
    let mut old: [f32; 2] = s.floats(0x44);
    let places = &places[..2 * done];
    ram.look(base.wrapping_add(low.wrapping_mul(width as i32).cast_unsigned()), len, |bytes, taps| {
        let args = (bytes, taps, places, low, level, dull);
        if stereo { values::<TOP, 2, 4>(args, &mut old, &mut y) } else { values::<TOP, 1, 2>(args, &mut old, &mut y) }
    })?;
    if !top {
        for c in 0..channels {
            s.put(0x44 + 4 * c, old[c]);
        }
    }
    s.store(ram);
    ram.store(cpu.r[8].wrapping_add(0xa), &step.to_le_bytes());
    for c in 0..channels {
        ram.store_floats(cpu.r[11].wrapping_add(RIGHT * c as u32), &y[c][..2 * done]);
    }
    cpu.r[10] = cpu.r[10].wrapping_add(every.wrapping_mul(done as u32));
    cpu.r[11] = cpu.r[11].wrapping_add(8 * done as u32);
    cpu.r[12] -= done as u32;
    let steps = if top { 85 } else { 155 } * done as u64;
    // The band is not at its end if a frame needs more; the loop goes on with that one.
    let pc = if top { 0x8950_e7c6 } else { 0x8950_eab8 };
    Some(Done { pc, steps })
}

/// The bands from the one that the CPU is in down to the lowest.
fn bands<const TOP: bool>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    // Where the OS goes on after each band, as its calls have it on the stack.
    const AFTER: [u32; 6] = [0x8950_e706, 0x8950_e720, 0x8950_e724, 0x8950_e728, 0x8950_e72c, 0x8950_e746];
    const FRAMES: [u32; 6] = [16, 8, 4, 2, 1, 1];
    let back = Part::<4>::load(ram, cpu.r[15])?.i(0).cast_unsigned();
    // The player that makes the other bands from sines has the first one done here, on its own.
    const FOR_SINES: u32 = 0x8950_db40;
    if TOP && back == FOR_SINES {
        let mut done = read_band::<true>(cpu, ram)?;
        if cpu.r[12] == 0 {
            cpu.r[15] = cpu.r[15].wrapping_add(4);
            cpu.pr = back;
            done.pc = back;
        }
        return Some(done);
    }
    let mut band = AFTER.iter().position(|a| *a == back)?;
    if (band == 0) != TOP {
        return None;
    }
    // The first one: nothing is done yet, so the OS may do it instead.
    let mut done = if TOP { read_band::<true>(cpu, ram)? } else { read_band::<false>(cpu, ram)? };
    while cpu.r[12] == 0 {
        if band == 5 {
            cpu.r[15] = cpu.r[15].wrapping_add(4);
            done.pc = AFTER[5];
            break;
        }
        // How dull a band is, which the lowest has for itself.
        if band == 0 || band == 4 {
            let at = cpu.r[8].wrapping_add(0x98);
            let share = f32::from_bits(if band == 0 { 0x3f73_3333 } else { 0x3f40_0000 });
            let open = Part::<4>::load(ram, at)?.f(0) * share;
            ram.store(at - 4, &(if open > 1.0 { 1.0 } else { open }).to_le_bytes());
        }
        band += 1;
        cpu.r[12] = FRAMES[band];
        cpu.r[10] = cpu.r[10].wrapping_sub(0x40);
        cpu.r[9] = cpu.r[9].wrapping_add(0x88);
        // The call's place on the stack.
        ram.store(cpu.r[15], &AFTER[band].to_le_bytes());
        done.pc = 0x8950_eab8;
        done.steps += 20;
        match read_band::<false>(cpu, ram) {
            Some(more) => done.steps += more.steps,
            None => break,
        }
    }
    Some(done)
}

/// Joins the bands of a VariPhrase sample, from the lowest up: each stage makes twice the samples and adds the
/// next band. Then the gain on its way to its target. `r8` the oscillator, `r11` the output.
///
/// The samples of a stereo oscillator have it done by the OS.
fn join_bands(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let table = Part::<0x28>::load(ram, 0x8950_c7a0)?;
    let osc = cpu.r[8];
    let mut s = Part::<CHANNEL>::load(ram, osc.wrapping_add(JOINED))?;
    let back: [f32; 4] = table.floats(0);
    let [outer, middle, inner]: [f32; 3] = table.floats(0x10);
    for i in 0..2 {
        s.put(0xf0 + 4 * i, s.f(0xf0 + 4 * i) + s.f(0xf8 + 4 * i));
    }
    // The input, the output (which the next band is in), the past of the filter, the samples in.
    for (input, output, past, n) in [(0xf0, 0xe0, 0x1b8, 2), (0xe0, 0xc0, 0x1a0, 4), (0xc0, 0x80, 0x188, 8)] {
        let mut h: [f32; 4] = s.floats(past);
        for i in 0..n {
            let x = s.f(input + 4 * i);
            for k in 0..2 {
                let new = dot(back, h) + x;
                let y = fma(h[0] + h[2], middle, new * outer);
                let y = fma(h[3], outer, fma(h[1], inner, y));
                let at = output + 8 * i + 4 * k;
                s.put(at, y + s.f(at));
                h = [new, h[0], h[1], h[2]];
            }
        }
        s.put_all(past, &h);
        // Below it, the OS leaves the two newest once more.
        s.put_all(past - 8, &h[..2]);
    }
    let end: [f32; 3] = table.floats(0x1c);
    last_stage(&mut s, end);
    let scale = Part::<4>::load(ram, 0x8950_c7c8)?.f(0);
    let [target, mut gain, rate]: [f32; 3] = Part::<12>::load(ram, osc.wrapping_add(0x80))?.floats(0);
    let rate = rate + rate;
    let mut out = Part::<{ STEP * 8 }> { at: cpu.r[11], bytes: [0; STEP * 8] };
    for i in 0..STEP / 2 {
        gain = fma(target - gain, rate, gain);
        let by = scale * gain;
        for k in 0..2 {
            let x = s.f(8 * i + 4 * k) * by;
            out.put_all(16 * i + 8 * k, &[x, x]);
        }
    }
    s.store(ram);
    ram.store(osc.wrapping_add(0x84), &gain.to_le_bytes());
    out.store(ram);
    cpu.r[9] = s.at;
    cpu.r[11] = out.at.wrapping_add(out.bytes.len() as u32);
    cpu.r[12] = 0;
    Some(Done { pc: 0x8950_c626, steps: 1135 + 320 })
}

/// Where the bands of the first channel meet.
const JOINED: u32 = 0x418;
/// The bands of one channel, and the past of their filters.
const CHANNEL: usize = RIGHT as usize;

fn last_stage(s: &mut Part<CHANNEL>, end: [f32; 3]) {
    let mut ring = 0x128;
    for i in 0..16 {
        let at = 8 * i;
        let old = s.f(at + 4);
        let p: [f32; 6] = s.floats(ring);
        let sum = dot([end[0], end[1], end[2], 1.0], [p[2], p[1], p[0], old]);
        s.put(at, s.f(at) + p[2]);
        let sum = dot([end[0], end[1], end[2], 1.0], [p[3], p[4], p[5], sum]);
        s.put(at + 4, sum);
        let new = s.f(0x80 + 4 * i);
        s.put(ring + 0x18, new);
        s.put(ring + 0x18 - 0x40, new);
        ring += 4;
    }
}

/// What the OS does all the time, notes or not: every 10 ms it moves its 384 clocks (envelopes and LFOs among them)
/// on by `r5`. A clock has 56 bytes: its rate or, for one that a beat drives, two; its place at 0x10; and where to
/// stop. `r4` what holds them.
fn ticks(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const SIZE: usize = 56;
    const GROUP: usize = 8;
    let k = Part::<0x18>::load(ram, 0x894f_0ab8)?;
    let (most, per, back) = (k.f(0), k.f(4), k.f(0x14));
    let by = f32::from(cpu.r[5] as i16);
    let first = cpu.r[4].wrapping_add(0x3040);
    let mut groups = 0;
    while groups < 384 / GROUP {
        let mut g = Part::<{ SIZE * GROUP }>::load(ram, first.wrapping_add((groups * GROUP * SIZE) as u32))?;
        for o in (0..SIZE * GROUP).step_by(SIZE) {
            let beat = g.i(o + 0x18) != 0;
            let rate = if beat { most / (g.f(o + 0x24) * g.f(o + 8) * per) } else { g.f(o + 8) * most / per };
            let rate = if rate > most {
                most
            } else if 1.0 > rate {
                1.0
            } else {
                rate
            };
            let mut at = fma(by, rate, g.f(o + 0x10));
            if beat {
                let end = g.f(o + 0x20);
                if !(end > at) && g.i(o + 0x28) == 0 {
                    at = end;
                }
            }
            if at > most {
                at += back;
                g.set(o + 0x28, 0);
            }
            g.put(o + 0x10, at);
        }
        g.store(ram);
        groups += 1;
    }
    Some(Done { pc: cpu.pr, steps: 384 * 45 })
}

/// Rooms for the sound to and from the effects: eight times four stereo frames.
const FRAMES_OUT: usize = 0x400;
const DRY: u32 = 0x89cf_7a78;

/// The effects' sound comes from memory that the CPU does not cache.
fn from_effects(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let half = Part::<4>::load(ram, 0x89cf_76ec)?.i(0).cast_unsigned();
    let input = Part::<FRAMES_OUT>::load(ram, (half << 10).wrapping_add(0xacc6_0000))?;
    let mut out = Part::<0x200> { at: 0x89cf_76f8, bytes: [0; 0x200] };
    for (to, from) in out.bytes.as_chunks_mut::<16>().0.iter_mut().zip(input.bytes.as_chunks::<32>().0) {
        to.copy_from_slice(&from[..16]);
    }
    out.store(ram);
    Some(Done { pc: cpu.pr, steps: 640 })
}

/// The voices' sum in whole numbers.
fn to_whole(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let input = Part::<FRAMES_OUT>::load(ram, 0x89d2_cb10)?;
    let mut out = Part::<FRAMES_OUT> { at: DRY, bytes: [0; FRAMES_OUT] };
    for (to, from) in out.bytes.as_chunks_mut::<4>().0.iter_mut().zip(input.bytes.as_chunks::<4>().0) {
        *to = whole(f32::from_le_bytes(*from)).to_le_bytes();
    }
    out.store(ram);
    Some(Done { pc: cpu.pr, steps: 1900 })
}

/// Adds what else goes to the effects, each part if it is on, and hands it all over. `r4` says whether the last one
/// has a place of its own.
fn sends(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let own = Part::<4>::load(ram, cpu.r[4].wrapping_add(0x20))?.i(0) != 0;
    let on = Part::<0x10>::load(ram, 0x89cf_7e88)?;
    // The three inputs: 16 bytes a frame, 8 and 4.
    let from = Part::<0x380>::load(ram, 0x89cf_76f8)?;
    let mut out = Part::<FRAMES_OUT>::load(ram, DRY)?;
    let mut steps = 700;
    let mut add = |on: bool, f: &dyn Fn(usize) -> [i32; 2]| {
        if on {
            steps += 600;
            for i in 0..32 {
                for (c, v) in f(i).into_iter().enumerate() {
                    out.set(32 * i + 4 * c, out.i(32 * i + 4 * c).wrapping_add(v));
                }
            }
        }
    };
    add(on.i(0) != 0, &|i| [0, 4].map(|c| from.i(16 * i + c) >> 4 & !0xff));
    add(on.i(4) != 0, &|i| [0, 4].map(|c| from.i(16 * i + c) >> 1));
    add(on.i(8) != 0, &|i| [0, 4].map(|c| from.i(0x200 + 8 * i + c)));
    add(on.i(12) != 0 && !own, &|i| [from.i(0x300 + 4 * i); 2]);
    if on.i(12) != 0 && own {
        steps += 400;
        for i in 0..32 {
            for c in [0x18, 0x1c] {
                out.set(32 * i + c, from.i(0x300 + 4 * i));
            }
        }
    }
    out.store(ram);
    let half = Part::<4>::load(ram, 0x89cf_76e8)?.i(0).cast_unsigned();
    out.at = (half << 10).wrapping_add(0xacc5_f800);
    out.store(ram);
    Some(Done { pc: cpu.pr, steps })
}

/// The mean of two sounds, each with a gain on its way to its target. `r4` the gains, `r5` and `r6` the sounds,
/// stereo, `r7` the output.
fn cross(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let share = Part::<4>::load(ram, 0x8952_7df0)?.f(0);
    let s = Part::<0x20>::load(ram, cpu.r[4])?;
    let a = Part::<{ STEP * 8 }>::load(ram, cpu.r[5])?;
    let b = Part::<{ STEP * 8 }>::load(ram, cpu.r[6])?;
    let mut out = Part::<{ STEP * 8 }> { at: cpu.r[7], bytes: [0; STEP * 8] };
    let mut gain: [f32; 2] = s.floats(0x18);
    let step = [(s.f(4) - gain[0]) * share, (s.f(8) - gain[1]) * share];
    for i in 0..STEP {
        for o in [8 * i, 8 * i + 4] {
            out.put(o, fma(b.f(o), gain[1], a.f(o) * gain[0]));
        }
        gain[0] += step[0];
        gain[1] += step[1];
    }
    out.store(ram);
    ram.store_floats(cpu.r[4].wrapping_add(0x18), &gain);
    Some(Done { pc: cpu.pr, steps: 480 })
}

/// A ring modulator with three gains on their way: `r5` the sound, `r6` what shapes it, `r7` the output.
fn shaped(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let share = Part::<4>::load(ram, 0x8952_7e70)?.f(0);
    let s = Part::<0x24>::load(ram, cpu.r[4])?;
    let a = Part::<{ STEP * 8 }>::load(ram, cpu.r[5])?;
    let b = Part::<{ STEP * 8 }>::load(ram, cpu.r[6])?;
    let mut out = Part::<{ STEP * 8 }> { at: cpu.r[7], bytes: [0; STEP * 8] };
    let mut gain: [f32; 3] = s.floats(0x18);
    let step: [f32; 3] = std::array::from_fn(|i| (s.f(4 + 4 * i) - gain[i]) * share);
    for i in 0..STEP {
        for o in [8 * i, 8 * i + 4] {
            out.put(o, (b.f(o) * gain[0] + gain[1]) * gain[2] * a.f(o));
        }
        for k in 0..3 {
            gain[k] += step[k];
        }
    }
    out.store(ram);
    ram.store_floats(cpu.r[4].wrapping_add(0x18), &gain);
    Some(Done { pc: cpu.pr, steps: 530 })
}

/// The peaks of a stereo sound in whole numbers, for the meters. `r4` where they are, `r5` the sound.
fn peaks(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let mut top = Part::<8>::load(ram, cpu.r[4].wrapping_add(0x138))?;
    let sound = Part::<{ STEP * 8 }>::load(ram, cpu.r[5].wrapping_add(8))?;
    for c in [0, 4] {
        let most = (0..STEP).fold(top.i(c), |most, i| most.max(sound.i(8 * i + c).wrapping_abs()));
        top.set(c, most);
    }
    top.store(ram);
    Some(Done { pc: cpu.pr, steps: 850 })
}

/// Silence for the voices' sum: the loop. `r2` where, `r6` how many times 32 bytes.
fn clear(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[6] != 32 || cpu.r[5] != 32 || cpu.fr[(cpu.fpscr >> 21 & 1) as usize][8] != 0 {
        return None;
    }
    ram.load::<FRAMES_OUT>(cpu.r[2])?;
    ram.store(cpu.r[2], &[0; FRAMES_OUT]);
    cpu.r[2] = cpu.r[2].wrapping_add(FRAMES_OUT as u32);
    cpu.r[5] = 0;
    cpu.r[6] = 0;
    cpu.r[0] = 4;
    Some(Done { pc: 0x894f_4e9e, steps: 600 })
}

/// The bank of float registers in use, and the other one.
#[inline(always)]
fn banks(cpu: &Cpu) -> [usize; 2] {
    let now = (cpu.fpscr >> 21 & 1) as usize;
    [now, 1 - now]
}

#[inline(always)]
fn regs(cpu: &Cpu, bank: usize) -> [f32; 16] {
    cpu.fr[bank].map(f32::from_bits)
}

#[inline(always)]
fn put_regs(cpu: &mut Cpu, bank: usize, f: &[f32; 16]) {
    cpu.fr[bank] = f.map(f32::to_bits);
}

/// `n` samples of the ring of `size` at `line`, those from place `first` on as they were `delay` ago.
#[inline]
fn past(ram: &mut impl Ram, line: u32, size: usize, first: usize, delay: usize, n: usize) -> Option<[f32; STEP]> {
    let from = if first >= delay { first - delay } else { first + size - delay };
    let mut bytes = [0u8; 4 * STEP];
    let (a, b) = bytes[..4 * n].split_at_mut(4 * n.min(size - from));
    ram.load_some(line.wrapping_add(4 * from as u32), a)?;
    if !b.is_empty() {
        ram.load_some(line, b)?;
    }
    let b = bytes.as_chunks::<4>().0;
    Some(std::array::from_fn(|i| f32::from_le_bytes(b[i])))
}

/// Puts samples into the ring from place `first` on.
#[inline]
fn put_line(ram: &mut impl Ram, line: u32, size: usize, first: usize, new: &[f32]) {
    let (a, b) = new.split_at(new.len().min(size - first));
    ram.store_floats(line.wrapping_add(4 * first as u32), a);
    if !b.is_empty() {
        ram.store_floats(line, b);
    }
}

/// The sample `delay` before number `i`: one of this step if it is that new.
#[inline(always)]
fn ago(old: &[f32; STEP], new: &[f32; STEP], delay: usize, i: usize) -> f32 {
    if delay != 0 && i >= delay { new[i - delay] } else { old[i] }
}

/// Two delay lines that feed themselves, each with a filter and an all-pass in its way, for one channel, on both
/// sides, in place.
fn feedback_lines(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let count = cpu.r[13] as usize;
    let size = usize::try_from(cpu.r[12].cast_signed()).ok()?;
    let last = usize::try_from(cpu.r[6].cast_signed()).ok()?;
    let delays = [cpu.r[2], cpu.r[3], cpu.r[4], cpu.r[5]].map(|d| d as usize);
    if count != STEP || size < STEP || last >= size || delays.iter().any(|d| *d >= size) {
        return None;
    }
    let mut own = Part::<0x28>::load(ram, cpu.r[1].wrapping_add(0x34))?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let glide = Part::<8>::load(ram, cpu.r[11])?;
    let first = if last + 1 >= size { 0 } else { last + 1 };
    let lines = [cpu.r[9], cpu.r[14]];
    let mut old = [[0f32; STEP]; 4];
    for k in 0..4 {
        old[k] = past(ram, lines[k & 1], size, first, delays[k], STEP)?;
    }
    let mut new = [[0f32; STEP]; 2];
    let [bank, other] = banks(cpu);
    let mut f = regs(cpu, bank);
    let mut now = [0, 1];
    let mut kept = [0f32; 2];
    for i in 0..STEP {
        if i % 4 == 0 {
            f[4] += own.f(0x20);
            let level = own.f(0xc);
            own.put(0xc, fma(glide.f(0), own.f(0x24) - level, level));
        }
        let x = frames.f(8 * i) - own.f(0);
        own.put(0, own.f(0) + own.f(4) * x);
        kept = [f[4], f[5]];
        let mut sum = 0.0;
        for c in 0..2 {
            // The registers of this line: its filter, the all-pass's share and past, and what went in before.
            let (low, share, was, fed) = (14 + c, 8 + c, 10 + 2 * c, 11 + 2 * c);
            let a = ago(&old[now[c]], &new[c], delays[now[c]], i) * (1.0 - f[5]);
            let b = ago(&old[2 + c], &new[c], delays[2 + c], i) * f[5];
            f[low] = f[low] * (1.0 - f[7]) + (b + a) * f[7];
            let t = f[low] - (1.0 - f[share]) * f[was];
            let y = (1.0 - f[share]) * t + f[was];
            f[was] = t;
            let z = (x - y) * f[4];
            let v = f[fed] * f[6] + (1.0 + f[6]) * z + y;
            f[fed] = z;
            new[c][i] = v;
            sum = if c == 0 { v } else { v + sum };
        }
        let y = sum * own.f(0xc);
        frames.put(8 * i, y);
        frames.put(8 * i + 4, y);
        f[5] += glide.f(4);
        if f[5] > 1.0 {
            f[5] = 1.0;
            own.put(0x14, own.f(0x18));
            now = [2, 3];
        }
    }
    put_regs(cpu, bank, &f);
    cpu.fr[other][4] = kept[0].to_bits();
    cpu.fr[other][5] = kept[1].to_bits();
    for c in 0..2 {
        put_line(ram, lines[c], size, first, &new[c]);
    }
    own.store(ram);
    frames.store(ram);
    cpu.r[6] = ((first + STEP - 1) % size) as u32;
    cpu.r[7] = cpu.r[7].wrapping_add(8 * STEP as u32);
    if now == [2, 3] {
        cpu.r[2] = cpu.r[4];
        cpu.r[3] = cpu.r[5];
    }
    cpu.r[13] = 0;
    Some(Done { pc: 0x8950_08bc, steps: 4700 })
}

/// A tape echo of 8 bits as an oscillator: a triangle, less what two heads of the tape hold, goes onto the tape.
/// The CPU's stack holds most of its values.
fn echo(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const LEN: usize = 2700;
    let count = cpu.r[11] as usize;
    if count == 0 || count > STEP {
        return None;
    }
    let mut s = Part::<0x34>::load(ram, cpu.r[15])?;
    let k = Part::<0x18>::load(ram, 0x8950_7d20)?;
    let first = Part::<0x14>::load(ram, 0x8950_7a6c)?;
    let unit = Part::<8>::load(ram, 0x8950_4a34)?;
    let (unit, tape) = (unit.f(0), unit.i(4).cast_unsigned());
    let tape = tape.wrapping_add(cpu.r[9].wrapping_mul(LEN as u32));
    let held = Part::<LEN>::load(ram, tape)?;
    let mut held = held.bytes;
    let mut place = Part::<4>::load(ram, cpu.r[10])?.i(0);
    let mut low = Part::<4>::load(ram, cpu.r[8])?.f(0);
    let goal = Part::<4>::load(ram, s.i(8).cast_unsigned().wrapping_add(0x80))?.f(0);
    let resets = s.i(0xc);
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let (one, mut gain, mut phase) = (f[12], f[13], f[15]);
    let mut bit = cpu.r[14];
    let mut ends = cpu.r[13];
    let (peak, step, fade) = (s.f(0x18), s.f(0x14), s.f(0x24));
    let times = [s.f(0), s.f(0) * s.f(0x2c)];
    let mut noise = s.f(0x20);
    let mut out = [0f32; 2 * STEP];
    let mut written = [(0usize, 0u8); STEP];
    let mut last = 0.0;
    for i in 0..count {
        if bit & resets.cast_unsigned() != 0 {
            phase = 0.0;
        }
        let rise = if peak > phase { phase / peak } else { (one - phase) / s.f(0x28) };
        phase += step;
        let mut y = fma(rise, 2.0, s.f(0x10));
        if !(one > phase) {
            phase += -1.0;
            ends |= bit;
        }
        y *= first.f(0);
        for (h, by) in [first.f(8), s.f(0x30)].into_iter().enumerate() {
            let back = whole(times[h]);
            let part = times[h] - back as f32;
            let wrap = |at: i32| if at < 0 { at.wrapping_add(LEN as i32) } else { at };
            let at = place.wrapping_sub(back);
            let (at, before) = (wrap(at), wrap(at.wrapping_sub(1)));
            let get = |at: i32| Some(f32::from(held.get(usize::try_from(at).ok()?)?.cast_signed()));
            let v = fma(get(at)?, 1.0 - part, get(before)? * part);
            y = fma(v / unit, by, y);
        }
        last = if y > one {
            one
        } else if -1.0 > y {
            s.f(0x10)
        } else {
            y
        };
        let mut z = fma(last, k.f(0), low);
        low = fma(z, k.f(4), low);
        place = if place.wrapping_add(1) >= LEN as i32 { 0 } else { place.wrapping_add(1) };
        let to = usize::try_from(place).ok()?;
        written[i] = (to, whole(z * k.f(8) * unit) as u8);
        held[to] = written[i].1;
        z = (z + noise) * gain * k.f(0x10);
        bit <<= 1;
        out[2 * i] = z;
        out[2 * i + 1] = z;
        noise *= fade;
        gain = fma(goal - gain, k.f(0x14), gain);
        f[14] = z;
    }
    for (at, v) in &written[..count] {
        ram.store(tape.wrapping_add(*at as u32), &[*v]);
    }
    s.put(4, last);
    s.put(0x20, noise);
    s.store(ram);
    ram.store_floats(cpu.r[12], &out[..2 * count]);
    ram.store(cpu.r[10], &place.to_le_bytes());
    ram.store(cpu.r[8], &low.to_le_bytes());
    (f[13], f[15]) = (gain, phase);
    put_regs(cpu, bank, &f);
    cpu.r[11] = 0;
    cpu.r[12] = cpu.r[12].wrapping_add(8 * count as u32);
    cpu.r[13] = ends;
    cpu.r[14] = bit;
    Some(Done { pc: 0x8950_7af4, steps: 265 * count as u64 })
}

/// A delay line that is added to the sound, from one delay to another, one channel on both sides, in place.
fn short_line(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let size = usize::try_from(cpu.r[6].cast_signed()).ok()?;
    let last = usize::try_from(cpu.r[10].cast_signed()).ok()?;
    let delays = [cpu.r[13] as usize, cpu.r[14] as usize];
    if cpu.r[9] as usize != STEP || size <= STEP || last >= size || delays.iter().any(|d| *d + 1 >= size) {
        return None;
    }
    let first = if last + 1 >= size { 0 } else { last + 1 };
    let mut old = [[[0f32; STEP]; 2]; 2];
    for (old, d) in old.iter_mut().zip(delays) {
        *old = [past(ram, cpu.r[11], size, first, d, STEP)?, past(ram, cpu.r[11], size, first, d + 1, STEP)?];
    }
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let mut new = [0f32; STEP];
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    // Every four samples was meant, but the OS does it once.
    f[4] += f[5];
    for i in 0..STEP {
        let x = frames.f(8 * i) - f[12];
        f[12] = fma(x, f[13], f[12]);
        let tap = |k: usize| {
            let a = ago(&old[k][0], &new, delays[k], i) * (1.0 - f[6]);
            a + ago(&old[k][1], &new, delays[k] + 1, i) * f[6]
        };
        let y = (tap(0) * (1.0 - f[8]) + tap(1) * f[8]) * f[4] + x;
        new[i] = x;
        frames.put(8 * i, y);
        frames.put(8 * i + 4, y);
        f[8] += f[11];
        if f[8] > 1.0 {
            f[8] = 1.0;
            f[9] = f[10];
            f[6] = f[7];
        }
    }
    put_line(ram, cpu.r[11], size, first, &new);
    frames.store(ram);
    put_regs(cpu, bank, &f);
    cpu.r[0] = 0;
    cpu.r[7] = cpu.r[7].wrapping_add(8 * STEP as u32);
    cpu.r[9] = 0;
    cpu.r[10] = ((first + STEP - 1) % size) as u32;
    Some(Done { pc: 0x894f_a9ca, steps: 2150 })
}

/// A frequency shifter: the sound and the same a quarter of a turn on, from a filter of 32 weights at every other
/// sample, each times a sine. The shift glides every four samples.
fn shifter(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const TAPS: usize = 32;
    /// Samples before the first that the filter sees.
    const PAST: usize = 2 * TAPS - 2;
    let size = usize::try_from(cpu.r[13].cast_signed()).ok()?;
    let last = usize::try_from(cpu.r[12].cast_signed()).ok()?;
    if cpu.r[8] as usize != STEP || cpu.r[10] != 0 || size < PAST + STEP || last >= size {
        return None;
    }
    let line = Part::<4>::load(ram, cpu.r[4].wrapping_add(8))?.i(0).cast_unsigned();
    let consts = Part::<8>::load(ram, cpu.r[14].wrapping_add(8))?;
    let weights: [f32; TAPS] = Part::<{ 4 * TAPS }>::load(ram, consts.i(0).cast_unsigned())?.floats(0);
    let turn = consts.f(4);
    let sine = Part::<{ 4 * 130 }>::load(ram, cpu.r[1])?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let first = if last + 1 >= size { 0 } else { last + 1 };
    // The past, then the step.
    let mut x = [0f32; PAST + STEP];
    let from = (first + size - PAST) % size;
    let (a, b) = x.split_at_mut(PAST.min(size - from));
    for (at, part) in [(from, a), (0, b)] {
        let n = part.len().min(PAST);
        let mut bytes = [0u8; 4 * PAST];
        ram.load_some(line.wrapping_add(4 * at as u32), &mut bytes[..4 * n])?;
        for (x, b) in part[..n].iter_mut().zip(bytes.as_chunks::<4>().0) {
            *x = f32::from_le_bytes(*b);
        }
    }
    let known = PAST.min(size - from);
    if known < PAST {
        x[PAST..].fill(0.0);
    }
    for i in 0..STEP {
        x[PAST + i] = frames.f(8 * i);
    }
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let (mut speed, mut side) = (0.0, 0.0);
    for i in 0..STEP {
        if i % 4 == 0 {
            f[1] += f[4];
            f[2] += f[12];
            (speed, side) = if 0.0 > f[1] { (-f[1], 1.0) } else { (f[1], -1.0) };
        }
        let at = |back: usize| x[PAST + i - back];
        // The weights of samples that came later in the group are added last, as the OS does it.
        let late = i % 4 / 2;
        let odd = i % 4 % 2;
        let skip = late + odd;
        let mut turned = 0.0;
        for k in skip..TAPS {
            turned = fma(weights[k], at(2 * k), turned);
        }
        for k in (0..skip).rev() {
            turned = fma(weights[k], at(2 * k), turned);
        }
        let straight = at(TAPS - 1);
        f[8] += speed;
        if f[8] > 1.0 {
            f[8] -= 1.0;
        }
        let place = f[8] * turn;
        let n = whole(place);
        let part = place - n as f32;
        let read = |n: i32| {
            let n = usize::try_from(n).ok().filter(|n| *n < 129)?;
            Some(fma(part, sine.f(4 * n + 4), (1.0 - part) * sine.f(4 * n)))
        };
        let across = read(n)?;
        let along = read(if n + 32 > 127 { n + 32 - 128 } else { n + 32 })?;
        let wet = fma(side, straight * along, turned * (2.0 * across)) * f[2];
        let y = (1.0 - f[2]) * x[PAST + i] + wet;
        frames.put(8 * i, y);
        frames.put(8 * i + 4, y);
    }
    (f[5], f[6]) = (speed, side);
    let new: [f32; STEP] = std::array::from_fn(|i| x[PAST + i]);
    put_line(ram, line, size, first, &new);
    frames.store(ram);
    put_regs(cpu, bank, &f);
    let end = (first + STEP - 1) % size;
    cpu.r[7] = cpu.r[7].wrapping_add(8 * (STEP as u32 - 1));
    cpu.r[10] = STEP as u32;
    cpu.r[11] = 4 * ((end + size - (TAPS - 1)) % size) as u32;
    cpu.r[12] = end as u32;
    Some(Done { pc: 0x894f_de56, steps: 6200 })
}

/// Within -`top` and what the phase allows.
#[inline(always)]
fn between(x: f32, most: f32, least: f32) -> f32 {
    if x > most {
        most
    } else if least > x {
        least
    } else {
        x
    }
}

/// Two oscillators with a movable shape. The bank in use holds the phases and shapes; the other one how far those
/// go each sample, and the gain. `r1` the bit of the sample, `r6` those at which the phases start anew, `r0` gets
/// those at which the first one ends.
fn pulse(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let count = cpu.r[2] as usize;
    if count == 0 || count > STEP {
        return None;
    }
    let bias = Part::<4>::load(ram, cpu.r[7])?.f(0);
    let [bank, other] = banks(cpu);
    let (mut f, mut g) = (regs(cpu, bank), regs(cpu, other));
    let (top, low, slow) = (f[3], f[4], f[5]);
    let mut out = [0f32; 2 * STEP];
    let turn = |mut x: f32| {
        if top > x {
            if low > x {
                x += top;
            }
        } else {
            x -= top;
        }
        (x + x - top).abs() - top
    };
    let mut both = 0.0;
    for i in 0..count {
        if cpu.r[6] & cpu.r[1] != 0 {
            f[7] = 0.0;
            f[9] = 0.0;
        }
        let x = bias * f[8] + f[7];
        let a = (turn(x + x) + f[8]) * f[11];
        let a = between(a, f[7] + f[7] - top, -top);
        f[7] += f[6];
        let y = bias * f[10] + f[9];
        if !(top > f[7]) {
            cpu.r[0] |= cpu.r[1];
            f[7] -= top;
        }
        let b = (turn(y + y) + f[10]) * f[12];
        let b = between(b, f[9] + f[9] - top, -top);
        f[9] += f[14];
        both = a + b * f[13];
        if !(top > f[9]) {
            f[9] -= top;
        }
        f[8] = f[8] * slow + f[15];
        let y = (both + g[1]) * g[6];
        out[2 * i] = y;
        out[2 * i + 1] = y;
        g[14] = y;
        g[1] *= g[0];
        g[6] = g[6] * g[8] + g[7];
        f[10] = f[10] * g[15] + g[2];
        f[11] = f[11] * g[15] + g[4];
        f[12] = f[12] * g[15] + g[5];
        f[13] = f[13] * g[15] + g[3];
        cpu.r[1] <<= 1;
    }
    g[10..14].copy_from_slice(&f[10..14]);
    put_regs(cpu, bank, &f);
    put_regs(cpu, other, &g);
    cpu.fpul = both.to_bits();
    ram.store_floats(cpu.r[4], &out[..2 * count]);
    cpu.r[2] = 0;
    cpu.r[4] = cpu.r[4].wrapping_add(8 * count as u32);
    Some(Done { pc: 0x8950_8194, steps: 118 * count as u64 })
}

/// Two bent triangles, each times a curve of its phase. The registers as in [`pulse`].
fn bent(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let count = cpu.r[2] as usize;
    if count == 0 || count > STEP {
        return None;
    }
    let ks: [u32; 4] = std::array::from_fn(|i| cpu.r[8 + i]);
    let mut k = [0f32; 4];
    for (k, at) in k.iter_mut().zip(ks) {
        *k = Part::<4>::load(ram, at)?.f(0);
    }
    let [one, least, two, start] = k;
    let way = Part::<12>::load(ram, cpu.r[7])?;
    let [bank, other] = banks(cpu);
    let (mut f, mut g) = (regs(cpu, bank), regs(cpu, other));
    let mut out = [0f32; 2 * STEP];
    let bow = |x: f32| x * (two - x.abs());
    let mut both = 0.0;
    for i in 0..count {
        if cpu.r[6] & cpu.r[1] != 0 {
            f[3] = 0.0;
            f[4] = 0.0;
            f[7] = start;
            f[8] = start;
        }
        let voice = |phase: f32, shape: f32, steep: f32| between((shape - (phase + phase - one).abs()) * steep, one, least);
        let wrapped = |x: f32, step: f32| {
            let x = x - step - step;
            if x > least { x } else { x + two }
        };
        let curve = |x: f32, with: f32| {
            let x = x.abs();
            x + x + with
        };
        let a = bow(voice(f[3], f[12], f[14]));
        f[7] = wrapped(f[7], f[5]);
        let a = a * bow(curve(f[7], -one));
        let phase = f[4];
        f[3] += f[5];
        if !(one > f[3]) {
            f[3] -= one;
            cpu.r[0] |= cpu.r[1];
        }
        let b = bow(voice(phase, f[13], f[15])) * f[11];
        f[8] = wrapped(f[8], f[6]);
        f[4] += f[6];
        let c = curve(f[8], least);
        g[10] = b;
        let b = b * ((two - c.abs()) * c);
        g[11] = f[11];
        g[12..16].copy_from_slice(&f[12..16]);
        both = -(a + b);
        if !(one > f[4]) {
            f[4] -= one;
        }
        let y = (both + g[1]) * g[2];
        out[2 * i] = y;
        out[2 * i + 1] = y;
        g[6] = y;
        g[1] *= g[0];
        g[2] = g[2] * g[4] + g[3];
        g[11] = g[11] * g[5] + g[7];
        g[12] = g[12] * g[5] + g[8];
        g[13] = g[13] * g[5] + g[9];
        g[14] = g[14] * g[5] + way.f(0);
        g[10] = way.f(8);
        g[15] = g[15] * g[5] + g[10];
        f[10..16].copy_from_slice(&g[10..16]);
        cpu.r[1] <<= 1;
    }
    put_regs(cpu, bank, &f);
    put_regs(cpu, other, &g);
    cpu.fpul = both.to_bits();
    ram.store_floats(cpu.r[4], &out[..2 * count]);
    cpu.r[2] = 0;
    cpu.r[4] = cpu.r[4].wrapping_add(8 * count as u32);
    Some(Done { pc: 0x8950_84de, steps: 140 * count as u64 })
}

/// The filter of four poles, each `KIND` with another sum of them as its output: one channel on both sides, in
/// place. Cutoff and resonance glide every four samples.
fn svf<const KIND: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[1] as usize != STEP || cpu.r[6] != 0 || cpu.r[0] != 4 {
        return None;
    }
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[5])?;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    for i in 0..STEP {
        if i % 4 == 0 {
            f[1] += f[4];
            f[2] += f[5];
        }
        let (damp, cut) = (f[1], f[2]);
        f[12] = fma(f[11], cut, f[12]);
        let high = fma(f[11], damp, -frames.f(8 * i) * damp - f[12]);
        f[11] = fma(cut, high, f[11]);
        f[10] = fma(cut, f[13], f[10]);
        let from = match KIND {
            0 => f[12] - f[10],
            1 => f[11] - f[10],
            2 => high - f[10],
            3 => high + f[11] - f[10],
            _ => high - f[11] - f[10],
        };
        let second = fma(damp, f[13], from);
        f[13] = fma(second, cut, f[13]);
        let y = match KIND {
            0 => f[10],
            1 => f[13],
            2 => second,
            3 => second + f[10],
            _ => second - f[10],
        };
        frames.put(8 * i, y);
        frames.put(8 * i + 4, y);
    }
    frames.store(ram);
    put_regs(cpu, bank, &f);
    cpu.r[5] = cpu.r[5].wrapping_add(8 * STEP as u32);
    cpu.r[6] = STEP as u32;
    Some(Done { pc: [0x8950_210a, 0x8950_21e2, 0x8950_22b2, 0x8950_2392, 0x8950_2472][KIND], steps: 700 })
}

/// The one of two poles.
fn svf_two(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[1] as usize != STEP || cpu.r[6] != 0 || cpu.r[0] != 4 {
        return None;
    }
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[5])?;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    for i in 0..STEP {
        if i % 4 == 0 {
            f[1] += f[4];
            f[2] += f[5];
        }
        f[12] = fma(f[11], f[2], f[12]);
        let high = fma(f[11], f[1], frames.f(8 * i) * f[13] - f[12]);
        f[11] = fma(high, f[2], f[11]);
        frames.put(8 * i, f[12]);
        frames.put(8 * i + 4, f[12]);
    }
    frames.store(ram);
    put_regs(cpu, bank, &f);
    cpu.r[5] = cpu.r[5].wrapping_add(8 * STEP as u32);
    cpu.r[6] = STEP as u32;
    Some(Done { pc: 0x8950_250c, steps: 380 })
}

/// A compressor that hears the sound before it comes: one channel on both sides, in place.
fn gate(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let size = usize::try_from(cpu.r[11].cast_signed()).ok()?;
    let last = usize::try_from(cpu.r[13].cast_signed()).ok()?;
    let delay = cpu.r[10] as usize;
    if cpu.r[8] as usize != STEP || cpu.r[9] != 0 || size < STEP || last >= size || delay >= size {
        return None;
    }
    let line = Part::<4>::load(ram, cpu.r[4].wrapping_add(8))?.i(0).cast_unsigned();
    let first = if last + 1 >= size { 0 } else { last + 1 };
    let old = past(ram, line, size, first, delay, STEP)?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let new: [f32; STEP] = std::array::from_fn(|i| frames.f(8 * i));
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    for i in 0..STEP {
        let y = if i >= delay { new[i - delay] } else { old[i] };
        f[12] = fma(f[10] - f[12], f[5], f[12]);
        f[11] = if new[i].abs() > f[11] { f[11] * f[4] + f[6] } else { f[11] * f[7] };
        f[10] = (f[9] / (f[11] + f[8]) * f[1] - f[1] + 1.0) * f[2];
        frames.put(8 * i, f[12] * y);
        frames.put(8 * i + 4, f[12] * y);
    }
    put_line(ram, line, size, first, &new);
    frames.store(ram);
    put_regs(cpu, bank, &f);
    cpu.r[7] = cpu.r[7].wrapping_add(8 * (STEP as u32 - 1));
    cpu.r[9] = STEP as u32;
    cpu.r[13] = ((first + STEP - 1) % size) as u32;
    Some(Done { pc: 0x894f_ad96, steps: 1320 })
}

/// A short delay that another sound moves, with the sound itself, each with a gain on its way.
fn moving_delay(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const LEN: usize = 0x1f0;
    if cpu.r[1] as usize != LEN || cpu.r[2] as usize != STEP || cpu.r[3] as usize >= LEN {
        return None;
    }
    let mut line = Part::<{ 4 * LEN }>::load(ram, cpu.r[10])?;
    let sound = Part::<{ STEP * 8 }>::load(ram, cpu.r[5])?;
    let by = Part::<{ STEP * 8 }>::load(ram, cpu.r[6])?;
    let first = (cpu.r[3] as usize + 1) % LEN;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let mut out = [0f32; 2 * STEP];
    let mut new = [0f32; STEP];
    let mut places = [0; 2];
    for i in 0..STEP {
        let at = (first + i) % LEN;
        let x = sound.f(8 * i);
        new[i] = x;
        line.put(4 * at, x);
        let back = (by.f(8 * i) + f[11]) * f[4] * f[12];
        let n = whole(back);
        let part = back - n as f32;
        let from = (at as i32).wrapping_sub(n);
        places = [from, from.wrapping_sub(1)].map(|p| if p < 0 { p.wrapping_add(LEN as i32) } else { p });
        let get = |p: i32| usize::try_from(p).ok().filter(|p| *p < LEN).map(|p| line.f(4 * p));
        let y = get(places[1])? * part + get(places[0])? * (1.0 - part);
        let y = (y + x * f[5]) * f[6];
        out[2 * i] = y;
        out[2 * i + 1] = y;
        for k in 0..3 {
            f[4 + k] += f[1 + k];
        }
    }
    put_line(ram, cpu.r[10], LEN, first, &new);
    ram.store_floats(cpu.r[7], &out);
    put_regs(cpu, bank, &f);
    cpu.r[2] = 0;
    cpu.r[3] = ((first + STEP - 1) % LEN) as u32;
    for r in 5..8 {
        cpu.r[r] = cpu.r[r].wrapping_add(8 * STEP as u32);
    }
    cpu.r[8] = places[0].cast_unsigned();
    cpu.r[9] = places[1].cast_unsigned();
    Some(Done { pc: 0x8952_7c2a, steps: 1600 })
}

/// A stereo sound with two gains, one that glides to its target and one that goes by steps.
fn swell(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[1] != 8 {
        return None;
    }
    let sound = Part::<{ STEP * 8 }>::load(ram, cpu.r[13])?;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let mut out = [0f32; 2 * STEP];
    for i in 0..STEP {
        f[14] += f[15];
        let by = f[7] * f[14];
        out[2 * i] = sound.f(8 * i) * by;
        out[2 * i + 1] = sound.f(8 * i + 4) * by;
        if i % 4 == 3 {
            f[7] = fma(f[2] - f[7], f[3], f[7]);
        }
    }
    ram.store_floats(cpu.r[11], &out);
    put_regs(cpu, bank, &f);
    cpu.r[1] = 0;
    cpu.r[11] = cpu.r[11].wrapping_add(8 * STEP as u32);
    cpu.r[13] = cpu.r[13].wrapping_add(8 * STEP as u32);
    Some(Done { pc: 0x8952_7b50, steps: 400 })
}

/// Three poles in a row and the feedback, then two more: `c` the weights of the first part, `d` those of the second,
/// with their gain in the third place. `s` and `t` what they remember.
#[inline(always)]
fn five_poles(x: f32, c: &[f32; 4], d: &[f32; 4], s: &mut [f32; 4], t: &mut [f32; 4]) -> f32 {
    let a = dot(*c, [0.0, s[0], s[1], x - c[0] * s[3]]);
    let b = dot(*c, [0.0, s[1], s[2], a]);
    let e = dot(*c, [0.0, s[2], s[3], b]);
    let back = e * c[0];
    let sum = back + e;
    *s = [x - back, a, b, e];
    let pair = [d[0], -d[0], 0.0, d[3]];
    let p = dot(pair, [sum, t[0], d[2], t[1]]);
    // What stands third is not used by the weights.
    let q = dot(pair, [p, t[2], 0.0, t[3]]);
    *t = [sum, p, p, q];
    q * d[2]
}

/// The filter that is modelled on a ladder: one channel on both sides, in place.
fn ladder(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[1] != 16 {
        return None;
    }
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let [near, far] = banks(cpu);
    let (mut n, mut p) = (regs(cpu, near), regs(cpu, far));
    let (mut c, mut d) = ([p[4], p[5], p[6], p[7]], [n[4], n[5], n[2], n[7]]);
    let mut s = [p[1], p[2], p[8], p[9]];
    let mut t = [n[1], n[3], n[9], n[11]];
    for i in 0..STEP {
        let y = five_poles(frames.f(8 * i), &c, &d, &mut s, &mut t);
        frames.put(8 * i, y);
        frames.put(8 * i + 4, y);
        for k in 0..4 {
            c[k] = c[k] * p[15] + p[[14, 12, 13, 11][k]];
        }
        d[0] = d[0] * n[15] + n[12];
        d[3] = d[3] * n[15] + n[13];
        d[2] = d[2] * n[15] + n[14];
    }
    frames.store(ram);
    p[4..8].copy_from_slice(&c);
    (p[1], p[2], p[8], p[9]) = (s[0], s[1], s[2], s[3]);
    (n[4], n[2], n[7]) = (d[0], d[2], d[3]);
    (n[1], n[3], n[9], n[11]) = (t[0], t[1], t[2], t[3]);
    put_regs(cpu, near, &n);
    put_regs(cpu, far, &p);
    cpu.r[1] = 0;
    cpu.r[7] = cpu.r[7].wrapping_add(8 * STEP as u32);
    Some(Done { pc: 0x8950_1a6a, steps: 1740 })
}

/// The same for two channels, which have the weights in common.
fn ladder_stereo(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[1] as usize != STEP {
        return None;
    }
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let places = [cpu.r[6], cpu.r[3], cpu.r[2], cpu.r[5]];
    let mut past = [[0f32; 4]; 4];
    for (past, at) in past.iter_mut().zip(places) {
        *past = Part::<16>::load(ram, at)?.floats(0);
    }
    let [near, far] = banks(cpu);
    let (mut n, mut p) = (regs(cpu, near), regs(cpu, far));
    let (mut c, mut d) = ([p[4], p[5], p[6], p[7]], [n[4], n[5], n[2], n[7]]);
    let [s0, s1, t0, t1] = &mut past;
    for i in 0..STEP {
        let y = five_poles(frames.f(8 * i), &c, &d, s0, t0);
        frames.put(8 * i, y);
        let y = five_poles(frames.f(8 * i + 4), &c, &d, s1, t1);
        frames.put(8 * i + 4, y);
        for k in 0..4 {
            c[k] = c[k] * p[15] + p[[14, 12, 13, 11][k]];
        }
        d[0] = d[0] * n[15] + n[12];
        d[3] = d[3] * n[15] + n[13];
        d[2] = d[2] * n[15] + n[14];
    }
    frames.store(ram);
    for (past, at) in past.iter().zip(places) {
        ram.store_floats(at, past);
    }
    p[4..8].copy_from_slice(&c);
    (n[4], n[2], n[7]) = (d[0], d[2], d[3]);
    put_regs(cpu, near, &n);
    put_regs(cpu, far, &p);
    cpu.r[1] = 0;
    cpu.r[7] = cpu.r[7].wrapping_add(8 * STEP as u32);
    Some(Done { pc: 0x8950_1bca, steps: 3750 })
}

/// A curve from a table and a filter of two poles behind it: one channel on both sides, in place.
fn shaper(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[12] as usize != STEP || cpu.r[6] != 0 {
        return None;
    }
    let way = Part::<8>::load(ram, cpu.r[15].wrapping_add(0xc))?;
    let k = Part::<0x1c>::load(ram, cpu.r[13])?;
    let table = Part::<{ 4 * 128 }>::load(ram, cpu.r[14])?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let mut n = 0;
    for i in 0..STEP {
        if i % 4 == 0 {
            f[1] += way.f(0);
            f[2] += way.f(4);
        }
        let x = fma(frames.f(8 * i) * f[4], k.f(0x14), k.f(0x14));
        n = whole(x);
        let part = x - n as f32;
        let bent = if n >= 127 {
            table.f(4 * 127)
        } else if n < 0 {
            table.f(0)
        } else {
            let at = 4 * n as usize;
            fma(1.0 - part, table.f(at), table.f(at + 4) * part)
        };
        let y = ((k.f(0x18) * x - 1.0) * (1.0 - f[1]) + bent * f[1]) * f[5];
        f[7] = fma(f[2], f[6], f[7]);
        f[6] = fma(f[2], y - f[6] - f[7], f[6]);
        let y = f[7] - f[8];
        f[8] = fma(k.f(8), y, f[8]);
        frames.put(8 * i, y * f[12]);
        frames.put(8 * i + 4, y * f[12]);
    }
    frames.store(ram);
    put_regs(cpu, bank, &f);
    cpu.r[6] = STEP as u32;
    cpu.r[7] = cpu.r[7].wrapping_add(8 * (STEP as u32 - 1));
    cpu.r[8] = n.cast_unsigned();
    Some(Done { pc: 0x8950_3ed2, steps: 1900 })
}

/// The widest picture row that is copied here.
const ROW: usize = 1024;

/// Whether two areas of memory have a byte in common.
fn overlap(a: u32, an: usize, b: u32, bn: usize) -> bool {
    let (a, b) = (u64::from(a & 0x1fff_ffff), u64::from(b & 0x1fff_ffff));
    a < b + bn as u64 && b < a + an as u64
}

/// The screen: copies a picture, but for the pixels of the color that stands for none.
fn picture(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const NONE: u8 = 0x7c;
    let own = Part::<0x10>::load(ram, cpu.r[15].wrapping_add(0x34))?;
    let (to_next, from, from_next) = (own.i(0).cast_unsigned(), own.i(4).cast_unsigned(), own.i(8).cast_unsigned());
    let eights = own.i(12);
    let (all, wide) = (cpu.r[13].cast_signed(), cpu.r[7] as usize);
    if all <= 0 || wide > ROW || eights <= 0 || eights as usize != wide / 8 {
        return None;
    }
    // Not too long at a time, for the interrupts.
    let rows = all.min((4096 / wide).max(1) as i32);
    let (mut to, mut row) = (cpu.r[12], cpu.r[11]);
    // All rows are looked at first: nothing may be done if one of them is not in the memory or on top of another.
    let (mut a, mut b) = ([0u8; ROW], [0u8; ROW]);
    for i in 0..rows.cast_unsigned() {
        let (s, d) = (from.wrapping_add(row).wrapping_add(from_next.wrapping_mul(i)), to.wrapping_add(to_next.wrapping_mul(i)));
        ram.load_some(s, &mut a[..1])?;
        ram.load_some(s.wrapping_add(wide as u32 - 1), &mut a[..1])?;
        ram.load_some(d, &mut a[..1])?;
        ram.load_some(d.wrapping_add(wide as u32 - 1), &mut a[..1])?;
        if overlap(s, wide, d, wide) {
            return None;
        }
    }
    for _ in 0..rows {
        ram.load_some(from.wrapping_add(row), &mut a[..wide])?;
        ram.load_some(to, &mut b[..wide])?;
        for (b, a) in b[..wide].iter_mut().zip(&a[..wide]) {
            *b = if *a == NONE { *b } else { *a };
        }
        ram.store_some(to, &b[..wide]);
        to = to.wrapping_add(to_next);
        row = row.wrapping_add(from_next);
    }
    (cpu.r[12], cpu.r[11], cpu.r[13], cpu.r[14]) = (to, row, (all - rows).cast_unsigned(), 0);
    Some(Done { pc: if rows == all { 0x8931_eb8a } else { 0x8931_ea84 }, steps: rows as u64 * (6 * wide as u64 + 25) })
}

/// The picture on its way from memory to the display's own, 32 bytes at a time. `r1` from where, `r6` to where, `r7`
/// how many times more.
fn to_display(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const TIMES: u32 = 64;
    let left = cpu.r[7].cast_signed();
    if left <= 0 {
        return None;
    }
    let times = left.cast_unsigned().min(TIMES);
    let len = 32 * times as usize;
    let mut bytes = [0u8; 32 * TIMES as usize];
    if !ram.shows(cpu.r[6], len) {
        return None;
    }
    ram.load_some(cpu.r[1], &mut bytes[..len])?;
    ram.show(cpu.r[6], &bytes[..len]);
    cpu.r[1] = cpu.r[1].wrapping_add(len as u32);
    cpu.r[6] = cpu.r[6].wrapping_add(len as u32);
    cpu.r[7] -= times;
    let pc = if cpu.r[7] == 0 { 0x8802_86c0 } else { cpu.pc };
    Some(Done { pc, steps: 27 * u64::from(times) })
}

/// The screen: a letter from its bits, `ink` and `paper` whether set and clear bits have a color.
fn letter(
    ram: &mut impl Ram, frame: u32, [mut to, mut from]: [u32; 2], [to_next, from_next]: [u32; 2], rows: i32, ink: bool, paper: bool,
) -> Option<(u64, usize)> {
    let own = Part::<0x4c>::load(ram, frame)?;
    let wide = own.i(0x48);
    if !(1..=256).contains(&wide) || !(1..=4096 / wide).contains(&rows) {
        return None;
    }
    let (wide, bytes) = (wide as usize, (wide as usize).div_ceil(8));
    let colors = [own.bytes[4], own.bytes[0]];
    let shown = [paper, ink];
    let (mut a, mut b) = ([0u8; 32], [0u8; 256]);
    for i in 0..rows.cast_unsigned() {
        let (s, d) = (from.wrapping_add(from_next.wrapping_mul(i)), to.wrapping_add(to_next.wrapping_mul(i)));
        ram.load_some(s, &mut a[..bytes])?;
        ram.load_some(d, &mut b[..wide])?;
        if overlap(s, bytes, d, wide) || overlap(frame, 0x100, d, wide) {
            return None;
        }
    }
    let mut used = [false; 2];
    for _ in 0..rows {
        ram.load_some(from, &mut a[..bytes])?;
        ram.load_some(to, &mut b[..wide])?;
        for (x, b) in b[..wide].iter_mut().enumerate() {
            let bit = usize::from(a[x / 8] >> (7 - x % 8) & 1);
            if shown[bit] {
                *b = colors[bit];
                used[bit] = true;
            }
        }
        ram.store_some(to, &b[..wide]);
        to = to.wrapping_add(to_next);
        from = from.wrapping_add(from_next);
    }
    // Where the OS puts the color on its way.
    if used[1] {
        ram.store_some(frame.wrapping_add(0x18), &own.bytes[..4]);
    }
    if used[0] {
        ram.store_some(frame.wrapping_add(0x20), &own.bytes[4..8]);
    }
    let last = usize::from(a[(wide - 1) / 8] >> (7 - (wide - 1) % 8) & 1);
    Some((rows as u64 * (18 * wide as u64 + 28), last))
}

/// A letter with both colors.
fn letter_on_paper(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frame = cpu.r[15];
    let own = Part::<0x68>::load(ram, frame)?;
    // The first bit of a byte; and the width once more.
    if own.bytes[0x2c] != 0x80 || own.i(0x64) != own.i(0x48) - 1 {
        return None;
    }
    let rows = own.i(0x54);
    let (to, from, next) = (own.i(0x58).cast_unsigned(), own.i(0x50).cast_unsigned(), [cpu.r[1], own.i(0x4c).cast_unsigned()]);
    let (steps, last) = letter(ram, frame, [to, from], next, rows, true, true)?;
    let n = rows.cast_unsigned();
    ram.store(frame.wrapping_add(0x38), &cpu.r[12].wrapping_add(n).to_le_bytes());
    let mut left = [0; 12];
    for (left, v) in left.as_chunks_mut::<4>().0.iter_mut().zip([from.wrapping_add(next[1].wrapping_mul(n)), u32::MAX, to.wrapping_add(next[0].wrapping_mul(n))]) {
        *left = v.to_le_bytes();
    }
    ram.store(frame.wrapping_add(0x50), &left);
    // Here the last pixel's color is in both places.
    let color = if last == 1 { &own.bytes[..4] } else { &own.bytes[4..8] };
    ram.store_some(frame.wrapping_add(0x18), color);
    ram.store_some(frame.wrapping_add(0x20), color);
    Some(Done { pc: 0x8931_e358, steps })
}

/// A letter of which one color, or both, may be clear.
fn letter_alone(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let own = Part::<0x88>::load(ram, cpu.r[15])?;
    if own.i(0x84) != own.i(0x48) - 1 {
        return None;
    }
    let next = [own.i(0x40).cast_unsigned(), own.i(0x4c).cast_unsigned()];
    let rows = cpu.r[8].cast_signed();
    let (steps, _) = letter(ram, cpu.r[15], [cpu.r[9], cpu.r[10]], next, rows, own.i(0x80) != 0, own.i(0x78) != 0)?;
    Some(Done { pc: 0x8931_e358, steps })
}

/// A patch's setting `id`: some bits of the patch at `patch`, as the table of all settings says.
#[inline]
fn setting(ram: &mut impl Ram, patch: u32, id: u32) -> Option<i32> {
    let e = Part::<12>::load(ram, 0x897a_167c_u32.wrapping_add((id as i16 as i32 * 12).cast_unsigned()))?;
    let h = |at: usize| u32::from(u16::from_le_bytes([e.bytes[at], e.bytes[at + 1]]));
    let bits = u32::from(e.bytes[2].cast_signed().unsigned_abs());
    let total = bits + u32::from(e.bytes[3]);
    if !(1..=16).contains(&bits) || total > 32 {
        return None;
    }
    let mut raw = [0u8; 4];
    let n = total.div_ceil(8);
    ram.load_some(patch.wrapping_add(h(0)), &mut raw[..n as usize])?;
    let v = (u32::from_be_bytes(raw) >> (32 - total)) & ((1 << bits) - 1);
    let (default, least, most) = (h(6), h(8), h(10));
    let v = if least != most && (v < least || v > most) { default } else { v };
    Some(v.wrapping_sub(h(4)).cast_signed())
}

/// The eight settings of a control of the matrix, out of the patch into the form that the voices use.
fn matrix_row(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let own = Part::<0x24>::load(ram, cpu.r[15])?;
    let patch = own.i(0xc).cast_unsigned();
    if patch == 0 || cpu.r[13] != 0x8947_d310 {
        return None;
    }
    let base = cpu.r[14].wrapping_mul(13).wrapping_add(0x300);
    let mut v = [0; 8];
    for (v, at) in v.iter_mut().zip([0x15, 0x17, 0x18, 0x1a, 0x1d, 0x1e, 0x1f, 0x20]) {
        *v = setting(ram, patch, base + at)?;
    }
    for v in &mut v[4..7] {
        *v = *v * 100 / 63;
    }
    let to = cpu.r[11].wrapping_add(1);
    ram.load_some(to, &mut [0; 7])?;
    ram.store(to, &std::array::from_fn::<u8, 7, _>(|i| v[i] as u8));
    let mut left = [0u8; 0x14];
    for (to, x) in left.as_chunks_mut::<4>().0.iter_mut().zip([0x315u32, 0x317, 0x318, 0x31a, 0x8208_2083]) {
        *to = x.to_le_bytes();
    }
    ram.store(cpu.r[15].wrapping_add(0x10), &left);
    cpu.r[0] = v[7].wrapping_mul(5).cast_unsigned();
    cpu.r[6] = v[7].cast_unsigned();
    cpu.r[14] = base + 0x20;
    Some(Done { pc: 0x894d_fa5c, steps: 700 })
}

/// One setting of a patch: `r4` the patch, `r5` which.
fn one_setting(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[4] == 0 {
        return None;
    }
    cpu.r[0] = setting(ram, cpu.r[4], cpu.r[5])?.cast_unsigned();
    Some(Done { pc: cpu.pr, steps: 80 })
}

/// Seven settings of one of the five rows of a tone, out of the patch. `r8` the row.
fn control_row(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let own = Part::<0x1c>::load(ram, cpu.r[15])?;
    let zone = Part::<4>::load(ram, 0x897a_0fc8_u32.wrapping_add(own.i(8).cast_unsigned() << 2))?.i(0).cast_unsigned();
    let zone = Part::<0xc>::load(ram, zone)?;
    if zone.bytes[0] != 1 || zone.i(8) == 0 {
        return None;
    }
    let patch = zone.i(8).wrapping_add(0xd06).wrapping_add(own.i(0xc).wrapping_mul(20)).cast_unsigned();
    let row = cpu.r[8];
    let first = cpu.r[11].wrapping_add(row.wrapping_mul(8));
    let to = own.i(0x18).cast_unsigned().wrapping_add(row.wrapping_mul(10));
    let mut v = [0; 7];
    for (v, at) in v.iter_mut().zip([0, 2, 3, 4, 5, 6, 7]) {
        *v = setting(ram, patch, first.wrapping_add(at))?;
    }
    // The byte at 1 is not one of them.
    ram.load::<9>(to)?;
    ram.store(to, &[v[0] as u8]);
    let wide = (v[1] as i16).to_le_bytes();
    ram.store(to.wrapping_add(2), &[wide[0], wide[1], v[2] as u8, v[3] as u8, v[4] as u8, v[5] as u8, v[6] as u8]);
    ram.store(cpu.r[15].wrapping_add(4), &patch.to_le_bytes());
    cpu.r[9] = first.wrapping_add(7);
    cpu.r[10] = to;
    cpu.r[12] = first.wrapping_add(6);
    cpu.r[13] = cpu.r[11].wrapping_add(7);
    cpu.r[14] = 0x8987_aefb;
    Some(Done { pc: 0x894e_07e8, steps: 660 })
}

/// The most that comes to a destination of the matrix, and with a minus the least.
fn most(ram: &mut impl Ram, destination: u32) -> Option<i32> {
    Some(i32::from(u16::from_le_bytes(ram.load(0x897c_f080_u32.wrapping_add(destination << 1))?)))
}

/// A MIDI value as the matrix has it, 0 to 127.
fn seven_bits(ram: &mut impl Ram, value: u32) -> Option<i32> {
    Some(i32::from(i16::from_le_bytes(ram.load(0x897c_f11e_u32.wrapping_add(value << 1))?)))
}

/// What a source of the matrix has now, for the voice at `voice`: `how` is the OS's function for its kind.
fn source(ram: &mut impl Ram, voice: u32, how: u32, id: u32) -> Option<i32> {
    /// The controllers that are chosen for the whole synth.
    const CHOSEN: u32 = 0x89d2_7efc;
    /// Controllers of a part.
    const OWN: u32 = 0x84;
    let part = |ram: &mut _| Some(u32::from_le_bytes(Ram::load(ram, voice.wrapping_add(0x168))?));
    let chosen = |ram: &mut _, n: u32| {
        let k = i8::from_le_bytes(Ram::load(ram, CHOSEN + n)?);
        if k == 0 || k == 0x20 {
            return Some(None);
        }
        let at = part(ram)?.wrapping_add(OWN).wrapping_add_signed(i32::from(k));
        let [v] = Ram::load(ram, at)?;
        Some(Some(u32::from(v)))
    };
    // From the middle to both sides.
    let both = |ram: &mut _, n: u32| {
        Some(match chosen(ram, n)? {
            None | Some(0) => 0,
            Some(v @ 0x40..) => seven_bits(ram, (v - 0x40) * 127 / 63)?,
            Some(v) => -(seven_bits(ram, (0x40 - v) * 127 / 63)? & 0xffff),
        })
    };
    let one = |ram: &mut _, n: u32| {
        Some(match chosen(ram, n)? {
            None => 0,
            Some(v) => seven_bits(ram, v)?,
        })
    };
    Some(match how {
        0x894e_6a90 => 0,
        0x894e_6aa0 => {
            let at = part(ram)?.wrapping_add(OWN).wrapping_add(id);
            let [v] = ram.load(at)?;
            seven_bits(ram, u32::from(v))?
        }
        0x894e_6ac0 => {
            let at = part(ram)?;
            i32::from(u16::from_le_bytes(ram.load(at)?)) - 0x2000
        }
        0x894e_6ae0 => {
            let at = part(ram)?;
            let [all] = ram.load(at.wrapping_add(2))?;
            let [key] = ram.load(voice.wrapping_add(2))?;
            let [own] = ram.load(at.wrapping_add(4 + u32::from(key)))?;
            seven_bits(ram, u32::from(all.max(own)))?
        }
        0x894e_6b10 => one(ram, 0)?,
        0x894e_6b50 => one(ram, 1)?,
        0x894e_6be0 => one(ram, 2)?,
        0x894e_6c20 => one(ram, 3)?,
        0x894e_6cb0 => one(ram, 4)?,
        0x894e_6cf0 => one(ram, 5)?,
        0x894e_6d30 => both(ram, 2)?,
        0x894e_6de0 => both(ram, 3)?,
        0x894e_6c60 => {
            let n = i16::from_le_bytes(ram.load(voice.wrapping_add(0x16c))?);
            let at = u32::from_le_bytes(ram.load(0x8987_ae78_u32.wrapping_add_signed(4 * i32::from(n)))?);
            let [v] = ram.load(at.wrapping_add(0x24))?;
            seven_bits(ram, u32::from(0x7f_u8.wrapping_sub(v)))?
        }
        0x894e_6c80 => {
            let [key] = ram.load(voice.wrapping_add(1))?;
            i32::from(key) * 122 - 7320
        }
        0x894e_6ca0 => {
            let [v] = ram.load(voice)?;
            seven_bits(ram, u32::from(v))?
        }
        _ => return None,
    })
}

/// The matrix of a voice: eight sources, and where one has moved, its two amounts anew. `r4` the voice.
fn sources(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const VALUES: usize = 0x9a;
    const AMOUNTS: usize = 0xaa;
    let voice = cpu.r[4];
    let mut own = Part::<0xca>::load(ram, voice)?;
    let mut now = [0; 8];
    for (i, now) in now.iter_mut().enumerate() {
        *now = i32::from(source(ram, voice, own.i(0x64 + 4 * i).cast_unsigned(), u32::from(own.bytes[4 + i]))? as i16);
    }
    let mut steps = 60 + 8 * 45;
    let mut moved = false;
    for (i, &now) in now.iter().enumerate() {
        if now == own.h(VALUES + 2 * i) {
            continue;
        }
        moved = true;
        steps += 50;
        own.set_h(VALUES + 2 * i, now);
        for k in 2 * i..2 * i + 2 {
            let way = 0x22 + 4 * k;
            let v = if now == 0 {
                0
            } else {
                let most = most(ram, u32::from(own.bytes[way]))?;
                ((now * own.h(way + 2)) >> 13).clamp(-most, most)
            };
            own.set_h(AMOUNTS + 2 * k, v);
        }
    }
    if moved {
        own.bytes.copy_within(0xc..0x22, 0x84);
        let from = Part { at: voice.wrapping_add(0x84), bytes: *own.bytes[0x84..].first_chunk::<0x46>()? };
        from.store(ram);
    }
    Some(Done { pc: cpu.pr, steps })
}

/// What all sources give to one destination: `r4` the voice, `r5` which.
fn destination(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let own = Part::<0xa8>::load(ram, cpu.r[4].wrapping_add(0x22))?;
    let sum = (0..16).filter(|i| u32::from(own.bytes[4 * i]) == cpu.r[5]).map(|i| own.h(0x88 + 2 * i)).sum::<i32>();
    let most = most(ram, cpu.r[5])?;
    cpu.r[0] = sum.clamp(-most, most).cast_unsigned();
    Some(Done { pc: cpu.pr, steps: 180 })
}

/// What the four rows of a tone's control give to destination `r5` for `r7`: `r4` the tone.
fn control_sum(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let own = Part::<{ 0x2c + 4 * 0x1e }>::load(ram, cpu.r[4])?;
    let on = own.bytes[0x24] != 0 && cpu.r[6] == 0;
    let rows = own.bytes[0x2c..].as_chunks::<0x1e>().0;
    let of = |r: &&[u8; 0x1e]| on && u32::from(r[0xb]) == cpu.r[5] && u32::from(r[0xa]) == cpu.r[7] && r[5] != 0;
    let sum = rows.iter().filter(of).map(|r| i32::from(r[0x1c].cast_signed())).sum::<i32>();
    cpu.r[0] = sum.cast_unsigned();
    Some(Done { pc: cpu.pr, steps: if on { 85 } else { 16 } })
}

/// What is at place `r5` of a list whose head is at `r4`, or 0: the OS counts along from the first one for each.
fn in_list(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let n = i32::from(cpu.r[5] as i16).max(0);
    // In case it goes round.
    if n > 256 {
        return None;
    }
    let mut node = u32::from_le_bytes(ram.load(cpu.r[4].wrapping_add(4))?);
    let mut steps = 18;
    for _ in 0..n {
        if node == 0 {
            break;
        }
        node = u32::from_le_bytes(ram.load(node.wrapping_add(4))?);
        steps += 5;
    }
    cpu.r[0] = if node == 0 { 0 } else { u32::from_le_bytes(ram.load(node)?) };
    Some(Done { pc: cpu.pr, steps })
}

/// Copy `r0` bytes from `r2` to `r1`.
fn copy(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const MOST: usize = 512;
    let (n, from, to) = (cpu.r[0] as usize, cpu.r[2], cpu.r[1]);
    // What overlaps is not for one go.
    if !(1..=MOST).contains(&n) || from.wrapping_sub(to).cast_signed().unsigned_abs() < n as u32 {
        return None;
    }
    let (mut bytes, mut there) = ([0; MOST], [0; MOST]);
    ram.load_some(from, &mut bytes[..n])?;
    ram.load_some(to, &mut there[..n])?;
    ram.store_some(to, &bytes[..n]);
    cpu.r[0] = i32::from(bytes[n - 1].cast_signed()).cast_unsigned();
    cpu.r[1] = to.wrapping_add(n as u32 & !3);
    Some(Done { pc: cpu.pr, steps: 12 + 4 * n as u64 })
}

/// The screen: a rectangle of one color. `r9` its width, `r10` from one row to the next, `r12` the color, `r13` where
/// to, `r14` the rows that are left.
fn rectangle(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const WIDE: usize = 1024;
    let (wide, all) = (cpu.r[9] as usize, cpu.r[14].cast_signed());
    if !(1..=WIDE).contains(&wide) || all <= 0 || cpu.r[11] != 0x8931_05d0 {
        return None;
    }
    let rows = all.cast_unsigned().min((4096 / wide) as u32);
    let row = |i: u32| cpu.r[13].wrapping_add(cpu.r[10].wrapping_mul(i));
    for i in 0..rows {
        ram.load_some(row(i), &mut [0])?;
        ram.load_some(row(i).wrapping_add(wide as u32 - 1), &mut [0])?;
    }
    let color = [cpu.r[12] as u8; WIDE];
    for i in 0..rows {
        ram.store_some(row(i), &color[..wide]);
    }
    cpu.r[13] = row(rows);
    cpu.r[14] -= rows;
    let pc = if cpu.r[14] == 0 { 0x8931_d920 } else { cpu.pc };
    Some(Done { pc, steps: u64::from(rows) * (50 + wide as u64 / 3) })
}

/// Some bytes out of a longer run of them, one after the other. `r1` to where, `r4` the reader with its place at 8,
/// `r5` how many more.
fn read_on(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const MOST: u32 = 1024;
    let (to, reader) = (cpu.r[1], cpu.r[4]);
    if cpu.r[5] == 0 || cpu.r[14] != 0 {
        return None;
    }
    let count = cpu.r[5].min(MOST);
    let len = count as usize;
    let from = Part::<4>::load(ram, reader.wrapping_add(8))?.i(0).cast_unsigned();
    if overlap(to, len, from, len) || overlap(to, len, reader, 12) {
        return None;
    }
    let mut bytes = [0u8; MOST as usize];
    ram.load_some(to, &mut bytes[..len])?;
    ram.load_some(from, &mut bytes[..len])?;
    ram.store_some(to, &bytes[..len]);
    ram.store(reader.wrapping_add(8), &from.wrapping_add(count).to_le_bytes());
    cpu.r[1] = to.wrapping_add(count);
    cpu.r[5] -= count;
    let pc = if cpu.r[5] == 0 { 0x8948_0dde } else { cpu.pc };
    Some(Done { pc, steps: 10 * u64::from(count) })
}

/// The screen: what is to be shown again grows by a rectangle, as far as that is within its bounds. `r4` the picture,
/// `r5` the rectangle: left, top, right and bottom.
fn to_draw_again(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let new = Part::<8>::load(ram, cpu.r[5])?;
    let own = Part::<0x14>::load(ram, cpu.r[4].wrapping_add(0x10))?;
    grown(own, std::array::from_fn(|i| new.h(2 * i))).store(ram);
    Some(Done { pc: cpu.pr, steps: 85 })
}

/// The part of a picture that says what is to be shown again, with a rectangle added.
fn grown(mut own: Part<0x14>, new: [i32; 4]) -> Part<0x14> {
    let any = own.i(0x10) != 0;
    for (i, &new) in new.iter().enumerate() {
        let (bound, old) = (own.h(8 + 2 * i), own.h(2 * i));
        let v = if i < 2 {
            let v = new.max(0).max(bound);
            if any { v.min(old) } else { v }
        } else {
            let v = new.min(bound);
            if any { v.max(old) } else { v }
        };
        own.set_h(2 * i, v);
    }
    own.set(0x10, if any { own.i(0x10) } else { 1 });
    own
}

/// What the screen's drawing starts from: the picture, its bounds and the two colors.
struct Canvas {
    picture: u32,
    base: u32,
    next: i32,
    /// Left, top, right and bottom.
    bounds: [i32; 4],
    /// Ink and paper, if they have a color.
    colors: [Option<u8>; 2],
    again: Part<0x14>,
}

impl Canvas {
    fn load(ram: &mut impl Ram, at: u32) -> Option<Self> {
        let own = Part::<0x28>::load(ram, at)?;
        let picture = own.i(0).cast_unsigned();
        let p = Part::<0xc>::load(ram, picture)?;
        Some(Self {
            picture,
            base: p.i(0).cast_unsigned(),
            next: p.h(8),
            bounds: std::array::from_fn(|i| own.h(4 + 2 * i)),
            colors: std::array::from_fn(|i| (own.i(0x1c + 4 * i) >= 0).then_some(own.bytes[0x24 + i])),
            again: Part::load(ram, picture.wrapping_add(0x10))?,
        })
    }
    fn place(&self, x: i32, y: i32) -> u32 {
        self.base.wrapping_add(self.next.wrapping_mul(y).wrapping_add(x).cast_unsigned())
    }
    /// Whether what is drawn from `at` on is clear of the picture's own description.
    fn clear_of(&self, at: u32, len: usize) -> bool {
        !overlap(self.picture, 0x24, at, len)
    }
    fn show_again(self, ram: &mut impl Ram, rectangle: [i32; 4]) {
        grown(self.again, rectangle.map(|v| i32::from(v as i16))).store(ram);
    }
}

/// The method at `place` of the object at `at`: the object it is for and its code.
fn method(ram: &mut impl Ram, at: u32, place: u32) -> Option<(u32, u32)> {
    let table = Part::<4>::load(ram, at.wrapping_add(0x18))?.i(0).cast_unsigned();
    let entry = Part::<12>::load(ram, table.wrapping_add(place))?;
    Some((at.wrapping_add(entry.i(0).cast_unsigned()), entry.i(8).cast_unsigned()))
}

/// The screen: a character of a text, from finding it in its font to what is to be shown again. `r4` where to draw,
/// `r5` and `r6` the place, `r7` the character, and on the stack the font. Gives its width.
fn character(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let font = Part::<4>::load(ram, cpu.r[15])?.i(0).cast_unsigned();
    let font = Part::<0x14>::load(ram, font)?;
    let (first, last) = (font.h(6), font.h(8));
    let within = |c: &i32| (first..=last).contains(c);
    let c = i32::from(cpu.r[7] as i16);
    // A small letter that the font does not have is a capital.
    let capital = Some(c - 0x20).filter(|_| (0x61..=0x7a).contains(&c));
    let c = Some(c).filter(within).or(capital.filter(within)).unwrap_or(font.h(10));
    if font.i(0x10) == 0 {
        return None;
    }
    let at = font.i(0x10).wrapping_add(i32::from((c - first) as i16) * 12).cast_unsigned();
    let glyph = Part::<12>::load(ram, at)?;
    let (on, how) = method(ram, cpu.r[4], 0x12c)?;
    if how != 0x8931_d310 || glyph.bytes[10] != 1 || glyph.i(0) == 0 {
        return None;
    }
    let width = glyph.h(4);
    let steps = 300 + draw_bits(ram, on, [cpu.r[5], cpu.r[6]].map(u32::cast_signed), &glyph)?;
    cpu.r[0] = width.cast_unsigned();
    Some(Done { pc: cpu.pr, steps })
}

/// A picture of one bit for each pixel, as far as it is within the bounds. Returns the steps.
fn draw_bits(ram: &mut impl Ram, on: u32, [x, y]: [i32; 2], bits: &Part<12>) -> Option<u64> {
    let canvas = Canvas::load(ram, on)?;
    let [left, top, right, bottom] = canvas.bounds;
    if x > right || y > bottom {
        return Some(0);
    }
    let (mut from, from_next) = (bits.i(0).cast_unsigned(), bits.h(8).cast_unsigned());
    let skip = (left - x).max(0);
    if skip > 0 && skip >= bits.h(4) {
        return Some(0);
    }
    let x = x + skip;
    let wide = (bits.h(4) - skip).min(right - x + 1);
    let rows = bits.h(6).min(bottom - y + 1);
    let again = [x, y, x + wide - 1, y + rows - 1];
    let above = (top - y).max(0);
    let rows = rows - above;
    if above > 0 && rows < 0 {
        return Some(0);
    }
    from = from.wrapping_add(from_next.wrapping_mul(above.cast_unsigned()));
    let rows = rows.max(0);
    let wide = usize::try_from(wide).ok().filter(|w| (1..=256).contains(w) && *w as i32 * rows <= 4096)?;
    let (from, skip) = (from.wrapping_add(skip.cast_unsigned() / 8), skip as usize % 8);
    let bytes = (skip + wide).div_ceil(8);
    let (mut a, mut b) = ([0u8; 33], [0u8; 256]);
    let places = |i: i32| (from.wrapping_add(from_next.wrapping_mul(i.cast_unsigned())), canvas.place(x, y + above + i));
    for i in 0..rows {
        let (s, d) = places(i);
        ram.load_some(s, &mut a[..bytes])?;
        ram.load_some(d, &mut b[..wide])?;
        if overlap(s, bytes, d, wide) || !canvas.clear_of(d, wide) {
            return None;
        }
    }
    let [ink, paper] = canvas.colors;
    if ink.is_some() || paper.is_some() {
        for i in 0..rows {
            let (s, d) = places(i);
            ram.load_some(s, &mut a[..bytes])?;
            ram.load_some(d, &mut b[..wide])?;
            for (x, b) in (skip..).zip(&mut b[..wide]) {
                let color = if a[x / 8] >> (7 - x % 8) & 1 == 1 { ink } else { paper };
                *b = color.unwrap_or(*b);
            }
            ram.store_some(d, &b[..wide]);
        }
    }
    canvas.show_again(ram, again);
    Some(u64::from(rows.cast_unsigned()) * (18 * wide as u64 + 28))
}

/// The screen: a line from left to right. `r4` where to draw, `r5` and `r7` the ends, `r6` the height.
fn level_line(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    line(cpu, ram, 0)
}

/// The screen: a line from top to bottom. `r4` where to draw, `r5` the place, `r6` and `r7` the ends.
fn upright_line(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    line(cpu, ram, 1)
}

/// A line along `way`: 0 to the right, 1 down.
fn line(cpu: &mut Cpu, ram: &mut impl Ram, way: usize) -> Option<Done> {
    const LONG: usize = 1024;
    let [a, b, c] = [cpu.r[5], cpu.r[6], cpu.r[7]].map(u32::cast_signed);
    let (across, ends) = if way == 0 { (b, [a, c]) } else { (a, [b, c]) };
    let own = Part::<0xc>::load(ram, cpu.r[4])?;
    let bound = |i: usize| own.h(4 + 2 * i);
    let (start, end) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
    if end < bound(way) || start > bound(way + 2) || across < bound(1 - way) || across > bound(3 - way) {
        return Some(Done { pc: cpu.pr, steps: 30 });
    }
    let (start, end) = (start.max(bound(way)), end.min(bound(way + 2)));
    let (on, how) = method(ram, cpu.r[4], [0x3cc, 0x3d8][way])?;
    if how != [0x8931_d800, 0x8931_d840][way] || on != cpu.r[4] {
        return None;
    }
    let canvas = Canvas::load(ram, on)?;
    let len = usize::try_from(end - start + 1).ok().filter(|n| (1..=LONG).contains(n))?;
    let from = if way == 0 { canvas.place(start, across) } else { canvas.place(across, start) };
    let steps = if let Some(color) = canvas.colors[0] {
        let next = if way == 0 { 1 } else { canvas.next };
        let span = usize::try_from(next).ok().filter(|n| (1..=LONG).contains(n))? * (len - 1) + 1;
        ram.load_some(from, &mut [0])?;
        ram.load_some(from.wrapping_add(span as u32 - 1), &mut [0])?;
        if !canvas.clear_of(from, span) {
            return None;
        }
        if way == 0 {
            ram.store_some(from, &[color; LONG][..len]);
        } else {
            for i in 0..len as u32 {
                ram.store(from.wrapping_add(i * next.cast_unsigned()), &[color]);
            }
        }
        [60 + len as u64 / 2, 50 + 2 * len as u64][way]
    } else {
        15
    };
    canvas.show_again(ram, if way == 0 { [start, across, end, across] } else { [across, start, across, end] });
    Some(Done { pc: cpu.pr, steps: 130 + steps })
}

/// The screen: the color that is drawn with from now on, `which` 0 for ink and 1 for paper: red, green and blue, or
/// negative for none. Returns the steps.
fn set_color(ram: &mut impl Ram, on: u32, which: u32, given: u32) -> Option<u64> {
    let value = on.wrapping_add(0x1c + 4 * which);
    let old = Part::<4>::load(ram, value)?.i(0).cast_unsigned();
    if old == given {
        return Some(15);
    }
    if given.cast_signed() >= 0 {
        if is_named(given) {
            return None;
        }
        let at = on.wrapping_add(0x24 + which);
        ram.load_some(at, &mut [0])?;
        ram.store(at, &[(given >> 16 & 0xe0 | given >> 11 & 0x1c | given >> 6 & 3) as u8]);
    }
    ram.store(value, &given.to_le_bytes());
    Some(75)
}

/// Whether a color is the number of one of a list.
fn is_named(color: u32) -> bool {
    color.cast_signed() >= 0x100_0000
}

/// One of the colors. `r4` where to draw, `r5` the color.
fn color<const WHICH: u32>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let steps = set_color(ram, cpu.r[4], WHICH, cpu.r[5])?;
    Some(Done { pc: cpu.pr, steps })
}

/// Both colors. `r4` where to draw, `r5` ink, `r6` paper.
fn both_colors(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let (ink, paper) = (method(ram, cpu.r[4], 0x24)?, method(ram, cpu.r[4], 0x54)?);
    if (ink.1, paper.1) != (0x8931_d170, 0x8931_d230) || is_named(cpu.r[5]) || is_named(cpu.r[6]) {
        return None;
    }
    Part::<0x28>::load(ram, ink.0)?;
    Part::<0x28>::load(ram, paper.0)?;
    let steps = 25 + set_color(ram, ink.0, 0, cpu.r[5])? + set_color(ram, paper.0, 1, cpu.r[6])?;
    Some(Done { pc: cpu.pr, steps })
}

/// Copies 32 bytes at a time. `r1` 32 before where to, `r5` from where, `r10` how many bytes are left.
fn blocks(cpu: &mut Cpu, ram: &mut impl Ram, end: u32) -> Option<Done> {
    const MOST: u32 = 4096;
    let (to, from) = (cpu.r[1].wrapping_add(32), cpu.r[5]);
    if cpu.r[10] < 32 || cpu.r[9] != 32 {
        return None;
    }
    let len = (cpu.r[10] & !31).min(MOST);
    let mut bytes = [0u8; MOST as usize];
    let bytes = &mut bytes[..len as usize];
    if overlap(to, bytes.len(), from, bytes.len()) {
        return None;
    }
    ram.load_some(to, bytes)?;
    ram.load_some(from, bytes)?;
    for (at, bytes) in (to..).step_by(1024).zip(bytes.chunks(1024)) {
        ram.store_some(at, bytes);
    }
    // The registers it went through.
    for (r, word) in [11, 12, 13, 14, 7, 4, 6, 2].into_iter().zip(bytes[len as usize - 32..].as_chunks::<4>().0) {
        cpu.r[r] = u32::from_le_bytes(*word);
    }
    cpu.r[1] = cpu.r[1].wrapping_add(len);
    cpu.r[5] = from.wrapping_add(len);
    cpu.r[10] -= len;
    Some(Done { pc: if cpu.r[10] < 32 { end } else { cpu.pc }, steps: u64::from(len / 32) * 20 })
}

/// Counts up to a number, to give a device its time.
fn pause(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let count = Part::<4>::load(ram, 0x8987_a698)?.i(0).max(0);
    Some(Done { pc: cpu.pr, steps: 10 + 6 * count.unsigned_abs() as u64 })
}

/// Sets `r6` bytes from `r4` on to `r5`; gives `r4` back.
fn fill(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const MOST: usize = 4096;
    let len = cpu.r[6] as usize;
    if len > MOST {
        return None;
    }
    if len > 0 {
        ram.load_some(cpu.r[4], &mut [0])?;
        ram.load_some(cpu.r[4].wrapping_add(len as u32 - 1), &mut [0])?;
        let bytes = [cpu.r[5] as u8; 1024];
        for at in (0..len).step_by(1024) {
            ram.store_some(cpu.r[4].wrapping_add(at as u32), &bytes[..(len - at).min(1024)]);
        }
    }
    cpu.r[0] = cpu.r[4];
    Some(Done { pc: cpu.pr, steps: 35 + len as u64 / 2 })
}

/// What [`check`] found.
#[derive(Clone, Debug)]
pub struct Checked {
    /// The routine's place.
    pub pc: u32,
    /// The steps the OS's own code took.
    pub steps: u64,
    /// Where memory differs: address, the OS's byte, the routine's.
    pub wrong: Vec<(u32, u8, u8)>,
    /// The CPU came to the place the routine named, with the same r8 to r15 (and r0, where it is a result).
    pub arrived: bool,
    /// Float registers that differ: 0 or 1 for the bank in use or the other, and the number. What the OS's code
    /// needs no more after the place may differ.
    pub regs: Vec<(u8, u8)>,
}

/// What a routine would write.
struct Dry<'a> {
    board: &'a mut Board,
    bytes: std::collections::BTreeMap<u32, u8>,
}

impl Ram for Dry<'_> {
    fn load<const N: usize>(&mut self, at: u32) -> Option<[u8; N]> {
        let mut out: [u8; N] = self.board.load(at)?;
        let from = at & PHYS;
        for (at, new) in self.bytes.range(from..from + N as u32) {
            out[(at - from) as usize] = *new;
        }
        Some(out)
    }
    fn load_some(&mut self, at: u32, bytes: &mut [u8]) -> Option<()> {
        self.board.load_some(at, bytes)?;
        let from = at & PHYS;
        for (at, new) in self.bytes.range(from..from + bytes.len() as u32) {
            bytes[(at - from) as usize] = *new;
        }
        Some(())
    }
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]) {
        self.store_some(at, bytes);
    }
    fn store_some(&mut self, at: u32, bytes: &[u8]) {
        self.bytes.extend((at & PHYS..).zip(bytes.iter().copied()));
    }
    fn shows(&self, at: u32, len: usize) -> bool {
        self.board.shows(at, len)
    }
    fn show(&mut self, at: u32, bytes: &[u8]) {
        self.store_some(at, bytes);
    }
}

/// The board, with a note of what was in each byte that the CPU writes.
struct Noted<'a> {
    board: &'a mut Board,
    old: std::collections::BTreeMap<u32, u8>,
}

impl Noted<'_> {
    fn note(&mut self, at: u32, len: u32) {
        for a in at..at + len {
            let old = self.board.read8(a);
            self.old.entry(a & PHYS).or_insert(old);
        }
    }
}

impl Bus for Noted<'_> {
    fn read8(&mut self, addr: u32) -> u8 {
        self.board.read8(addr)
    }
    fn read16(&mut self, addr: u32) -> u16 {
        self.board.read16(addr)
    }
    fn read32(&mut self, addr: u32) -> u32 {
        self.board.read32(addr)
    }
    fn write8(&mut self, addr: u32, value: u8) {
        self.note(addr, 1);
        self.board.write8(addr, value);
    }
    fn write16(&mut self, addr: u32, value: u16) {
        self.note(addr, 2);
        self.board.write16(addr, value);
    }
    fn write32(&mut self, addr: u32, value: u32) {
        self.note(addr, 4);
        self.board.write32(addr, value);
    }
    fn pending_interrupt(&mut self) -> Option<(u8, u32)> {
        None
    }
}

/// If the CPU is where a routine would take over, see what it would do, then let the OS's own code do it, one
/// instruction after the other, and compare. For tests: the clock stands still.
pub(crate) fn check(cpu: &mut Cpu, board: &mut Board) -> Option<Checked> {
    let pc = cpu.pc;
    let mut known = Known::default();
    let mut end = cpu.clone();
    let mut dry = Dry { board, bytes: std::collections::BTreeMap::new() };
    known.run(&mut end, &mut dry)?;
    let bytes = dry.bytes;
    let stack = cpu.r[15] & PHYS;
    let mut noted = Noted { board, old: std::collections::BTreeMap::new() };
    let mut steps = 0;
    // The letters end where the OS takes its registers from the stack again.
    let live = if end.pc == 0x8931_e358 { 15 } else { 8 };
    // What some count in.
    let count = |cpu: &Cpu| match pc {
        0x8802_868a => cpu.r[7],
        0x8948_0dca => cpu.r[5],
        _ => 0,
    };
    let there = |cpu: &Cpu| cpu.pc == end.pc && cpu.r[live..] == end.r[live..] && count(cpu) == count(&end);
    while steps == 0 || !there(cpu) && steps < 1_000_000 {
        cpu.step(&mut noted);
        steps += 1;
    }
    let old = noted.old;
    let mut wrong = Vec::new();
    for (&at, &new) in &bytes {
        let real = board.read8(at);
        if real != new {
            wrong.push((at, real, new));
        }
    }
    for (&at, &old) in &old {
        let real = board.read8(at);
        // What is below the stack pointer is dead.
        if !bytes.contains_key(&at) && real != old && !(stack - 0x1000..stack).contains(&at) {
            wrong.push((at, real, old));
        }
    }
    // Those that give a value back, or two.
    let given: &[usize] = match pc {
        0x8950_7520 | 0x8947_d310 | 0x894e_6fc0 | 0x894d_96d0 | 0x8936_e360 | 0x8932_20c0 | 0x8952_fedc => &[0],
        0x8952_f3fc => &[0, 1],
        _ => &[],
    };
    let arrived = there(cpu) && given.iter().all(|&r| cpu.r[r] == end.r[r]);
    let mut regs = Vec::new();
    for bank in 0..2 {
        for i in 0..16 {
            if cpu.fr[bank][i] != end.fr[bank][i] {
                regs.push(((bank ^ (cpu.fpscr >> 21 & 1) as usize) as u8, i as u8));
            }
        }
    }
    Some(Checked { pc, steps, wrong, arrived, regs })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_shift_is_as_the_cpu_has_it() {
        assert_eq!(shad(-5, 2), -20);
        assert_eq!(shad(-5, -1), -3);
        assert_eq!(shad(-5, -32), -1);
        assert_eq!(shad(5, -32), 0);
        assert_eq!(shad(0x4000_0000, -30), 1);
    }

    #[test]
    fn a_product_and_a_sum_are_rounded_once() {
        let x = 1.0 + f32::EPSILON;
        assert_eq!(fma(x, x, -1.0), 2.0 * f32::EPSILON + f32::EPSILON * f32::EPSILON);
    }

    #[test]
    fn nothing_is_done_without_the_code_it_stands_for() {
        let mut m = crate::Machine::new(vec![0; 1 << 20], crate::Model::VSynthXt, None);
        for pc in PCS {
            m.cpu.pc = pc;
            let before = m.cpu.clone();
            assert!(Known::default().run(&mut m.cpu, &mut m.board).is_none());
            assert_eq!(m.cpu.r, before.r);
        }
    }
}
