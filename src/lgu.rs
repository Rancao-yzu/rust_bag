//! LGU outputData 解码：兼容老 728B 头和新 2E44LC 132B 头。
//!
//! 老头：0x5AA5 + frameID + LGUNum + SGUNum + flag + objTrans[16] + ego +
//!       calib + ADAS + BLD + dotTrans[]
//! 新头：0x5AA5 + frameID + LGUNum + flags + ego(24) + calib(40) + BLD(60)
//!       + dotTrans[]，目标在单独的 sgu_data_N。

pub const OLD_FIXED_HEADER: usize = 728;
pub const NEW_FIXED_HEADER: usize = 132;
pub const DOT_SIZE: usize = 16;
pub const OBJ_SIZE: usize = 36;
pub const MAX_OLD_OBJECTS: usize = 16;

const OLD_OBJ_OFFSET: usize = 8;
const OLD_EGO_OFFSET: usize = 584;
const OLD_CALIB_OFFSET: usize = 644;
const OLD_ADAS_OFFSET: usize = 656;
const OLD_BLD_OFFSET: usize = 668;
const NEW_EGO_OFFSET: usize = 8;
const NEW_CALIB_OFFSET: usize = 32;
const NEW_BLD_OFFSET: usize = 72;

#[derive(Default)]
pub struct Ego {
    pub actual_spd: f32,
    pub yaw_rate: f32,
    pub lat_accel: f32,
    pub long_accel: f32,
    pub yaw_rate_sign: u8,
    pub actual_gear: u8,
    pub turn_light_left: u8,
    pub turn_light_right: u8,
    pub steer_angle: f32,
    pub wheel_speed: [f32; 4],
}

#[derive(Default)]
pub struct Calib {
    pub ego_car_spd_coef: f32,
    pub final_azi_result: f32,
    pub final_ele_result: f32,
}

#[derive(Default)]
pub struct Bld {
    pub delete_num: u16,
    pub warning_flag: u8,
    pub percent: i8,
    pub score: i16,
}

#[derive(Default)]
pub struct Dot {
    pub dist_raw: u16,
    pub vel_raw: i16,
    pub ang_azi_raw: i16,
    pub ang_ele_raw: i16,
    pub power: i8,
    pub snr: i8,
    pub rcs: i8,
    pub idx_loc_peer: u8,
    pub theta_qly: u8,
    pub phi_qly: u8,
    pub dv_qly: u8,
    pub is_azi_amb: u8,
}

impl Dot {
    pub fn dist(&self) -> f64 {
        self.dist_raw as f64 * 0.01
    }

    pub fn vel(&self) -> f64 {
        self.vel_raw as f64 * 0.01
    }

    pub fn ang_azi(&self) -> f64 {
        self.ang_azi_raw as f64 * 0.01
    }

    pub fn ang_ele(&self) -> f64 {
        self.ang_ele_raw as f64 * 0.01
    }

    /// 雷达局部坐标，和 Python 版 dots_to_local_xyz 一致。
    pub fn local_xyz(&self, invert: bool) -> (f64, f64, f64) {
        let sign = if invert { -1.0 } else { 1.0 };
        let range = self.dist();
        let az = (sign * self.ang_azi()).to_radians();
        let el = (sign * self.ang_ele()).to_radians();
        (range * az.cos(), range * az.sin(), range * el.sin())
    }
}

/// 老 728B 头里内嵌的 SGU 目标（36B，压缩整型）。
#[derive(Default)]
pub struct OldObject {
    pub dist_x: f32,
    pub dist_y: f32,
    pub length: f32,
    pub width: f32,
    pub yaw_deg: f32,
    pub obj_id: u8,
    pub obj_type: u8,
    pub dyn_flg: u8,
    pub bsd: i8,
    pub lca: i8,
    pub dow: i8,
    pub rcw: i8,
    pub rcta: i8,
    pub rctb: i8,
    pub fcta: i8,
    pub fctb: i8,
    pub refer_pt: u8,
    pub life_cycle: u8,
    pub history_mov_dist: f32,
    pub vel_x: f32,
    pub vel_y: f32,
    pub vel_abs_x: f32,
    pub vel_abs_y: f32,
    pub ttc: f32,
    pub ddci: f32,
}

pub struct LguFrame {
    pub is_new_protocol: bool,
    pub head: u16,
    pub frame_id: u16,
    pub dot_total: u16,
    pub dot_count: usize,
    pub sgu_num: u16,
    pub is_car_spd_oor: u8,
    pub dots: Vec<Dot>,
    pub objects: Vec<OldObject>,
    pub ego: Ego,
    pub calib: Calib,
    pub bld: Bld,
    pub adas: [bool; 12],
    pub raw_len: usize,
}

pub fn decode(data: &[u8]) -> Result<LguFrame, String> {
    if data.len() < NEW_FIXED_HEADER {
        return Err(format!("LGU outputData 过短: {}", data.len()));
    }
    let head = u16_at(data, 0);
    let frame_id = u16_at(data, 2);
    let lgu_num = u16_at(data, 4);
    let flag1 = data[6];
    let flag2 = data[7];

    let is_new = data.len() == NEW_FIXED_HEADER + lgu_num as usize * DOT_SIZE;

    if is_new {
        let dot_offset = NEW_FIXED_HEADER;
        let max_dots = (data.len() - dot_offset) / DOT_SIZE;
        let dot_count = (lgu_num as usize).min(max_dots);
        let dots = decode_dots(data, dot_offset, dot_count);
        Ok(LguFrame {
            is_new_protocol: true,
            head,
            frame_id,
            dot_total: lgu_num,
            dot_count,
            sgu_num: 0,
            is_car_spd_oor: flag1,
            dots,
            objects: Vec::new(),
            ego: parse_ego_new(data),
            calib: parse_calib(data, NEW_CALIB_OFFSET),
            bld: parse_bld(data, NEW_BLD_OFFSET),
            adas: [false; 12],
            raw_len: data.len(),
        })
    } else {
        if data.len() < OLD_FIXED_HEADER {
            return Err(format!(
                "LGU outputData 过短: {} < {}",
                data.len(),
                OLD_FIXED_HEADER
            ));
        }
        let obj_count = (flag1 as usize).min(MAX_OLD_OBJECTS);
        let objects = (0..obj_count)
            .map(|i| decode_old_object(data, OLD_OBJ_OFFSET + i * OBJ_SIZE))
            .collect();
        let max_dots = (data.len() - OLD_FIXED_HEADER) / DOT_SIZE;
        let dot_count = (lgu_num as usize).min(max_dots);
        let dots = decode_dots(data, OLD_FIXED_HEADER, dot_count);

        let mut adas = [false; 12];
        for (i, slot) in adas.iter_mut().enumerate() {
            *slot = data[OLD_ADAS_OFFSET + i] != 0;
        }

        Ok(LguFrame {
            is_new_protocol: false,
            head,
            frame_id,
            dot_total: lgu_num,
            dot_count,
            sgu_num: flag1 as u16,
            is_car_spd_oor: flag2,
            dots,
            objects,
            ego: parse_ego_old(data),
            calib: parse_calib(data, OLD_CALIB_OFFSET),
            bld: parse_bld(data, OLD_BLD_OFFSET),
            adas,
            raw_len: data.len(),
        })
    }
}

fn decode_dots(data: &[u8], offset: usize, count: usize) -> Vec<Dot> {
    (0..count)
        .map(|i| {
            let o = offset + i * DOT_SIZE;
            Dot {
                dist_raw: u16_at(data, o),
                vel_raw: i16_at(data, o + 2),
                ang_azi_raw: i16_at(data, o + 4),
                ang_ele_raw: i16_at(data, o + 6),
                power: data[o + 8] as i8,
                snr: data[o + 9] as i8,
                rcs: data[o + 10] as i8,
                idx_loc_peer: data[o + 11],
                theta_qly: data[o + 12],
                phi_qly: data[o + 13],
                dv_qly: data[o + 14],
                is_azi_amb: data[o + 15],
            }
        })
        .collect()
}

fn decode_old_object(data: &[u8], o: usize) -> OldObject {
    OldObject {
        dist_x: i16_at(data, o) as f32 * 0.01,
        dist_y: i16_at(data, o + 2) as f32 * 0.01,
        length: u16_at(data, o + 4) as f32 * 0.01,
        width: u16_at(data, o + 6) as f32 * 0.01,
        yaw_deg: i16_at(data, o + 8) as f32 * 0.01,
        obj_id: data[o + 10],
        obj_type: data[o + 11],
        dyn_flg: data[o + 12],
        bsd: data[o + 13] as i8,
        lca: data[o + 14] as i8,
        dow: data[o + 15] as i8,
        rcw: data[o + 16] as i8,
        rcta: data[o + 17] as i8,
        rctb: data[o + 18] as i8,
        fcta: data[o + 19] as i8,
        fctb: data[o + 20] as i8,
        refer_pt: data[o + 21],
        life_cycle: data[o + 22],
        history_mov_dist: data[o + 23] as f32 * 0.01,
        vel_x: i16_at(data, o + 24) as f32 * 0.01,
        vel_y: i16_at(data, o + 26) as f32 * 0.01,
        vel_abs_x: i16_at(data, o + 28) as f32 * 0.01,
        vel_abs_y: i16_at(data, o + 30) as f32 * 0.01,
        ttc: u16_at(data, o + 32) as f32 * 0.01,
        ddci: i16_at(data, o + 34) as f32 * 0.01,
    }
}

fn parse_ego_old(data: &[u8]) -> Ego {
    let o = OLD_EGO_OFFSET;
    Ego {
        actual_spd: f32_at(data, o),
        yaw_rate: f32_at(data, o + 4),
        lat_accel: f32_at(data, o + 8),
        long_accel: f32_at(data, o + 12),
        yaw_rate_sign: data[o + 16],
        actual_gear: data[o + 17],
        turn_light_left: data[o + 18],
        turn_light_right: data[o + 19],
        steer_angle: f32_at(data, o + 28),
        wheel_speed: [
            f32_at(data, o + 32),
            f32_at(data, o + 36),
            f32_at(data, o + 40),
            f32_at(data, o + 44),
        ],
    }
}

fn parse_ego_new(data: &[u8]) -> Ego {
    let o = NEW_EGO_OFFSET;
    Ego {
        actual_spd: f32_at(data, o),
        yaw_rate: f32_at(data, o + 4),
        lat_accel: f32_at(data, o + 8),
        long_accel: f32_at(data, o + 12),
        yaw_rate_sign: data[o + 16],
        actual_gear: data[o + 17],
        turn_light_left: 0,
        turn_light_right: 0,
        steer_angle: f32_at(data, o + 20),
        wheel_speed: [0.0; 4],
    }
}

fn parse_calib(data: &[u8], o: usize) -> Calib {
    Calib {
        ego_car_spd_coef: f32_at(data, o),
        final_azi_result: f32_at(data, o + 4),
        final_ele_result: f32_at(data, o + 8),
    }
}

fn parse_bld(data: &[u8], o: usize) -> Bld {
    Bld {
        delete_num: u16_at(data, o),
        warning_flag: data[o + 20],
        percent: data[o + 21] as i8,
        score: i16_at(data, o + 22),
    }
}

fn u16_at(data: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([data[o], data[o + 1]])
}

fn i16_at(data: &[u8], o: usize) -> i16 {
    i16::from_le_bytes([data[o], data[o + 1]])
}

fn f32_at(data: &[u8], o: usize) -> f32 {
    f32::from_le_bytes([data[o], data[o + 1], data[o + 2], data[o + 3]])
}
