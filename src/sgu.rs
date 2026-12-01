//! wfSguRawData 目标解码（2E44LC，每条 187 B）。

pub const SGU_SIZE: usize = 187;

const RAD_TO_DEG: f32 = 57.295_78;

#[derive(Default)]
pub struct SguObject {
    pub dist_x: f32,
    pub dist_y: f32,
    pub dist_z: f32,
    pub vel_x: f32,
    pub vel_y: f32,
    pub vel_abs_x: f32,
    pub vel_abs_y: f32,
    pub exist_prob: f32,
    pub length: f32,
    pub width: f32,
    pub height: f32,
    pub yaw_deg: f32,
    pub obj_id: u8,
    pub refer_pt: u8,
    pub dyn_flg: u8,
    pub obj_type: u8,
    pub life_cycle: u16,
    pub obj_unq_id: u32,
    pub bsd: i8,
    pub lca: i8,
    pub rcta: i8,
    pub dow: i8,
    pub rcw: i8,
    pub fcta: i8,
    pub rctb: i8,
    pub fctb: i8,
}

pub fn decode(payload: &[u8], count: usize) -> Vec<SguObject> {
    let max = payload.len() / SGU_SIZE;
    (0..count.min(max))
        .map(|i| {
            let o = i * SGU_SIZE;
            SguObject {
                dist_x: f32_at(payload, o),
                dist_y: f32_at(payload, o + 4),
                dist_z: f32_at(payload, o + 8),
                vel_x: f32_at(payload, o + 24),
                vel_y: f32_at(payload, o + 28),
                vel_abs_x: f32_at(payload, o + 40),
                vel_abs_y: f32_at(payload, o + 44),
                exist_prob: f32_at(payload, o + 72),
                length: f32_at(payload, o + 80),
                width: f32_at(payload, o + 84),
                height: f32_at(payload, o + 88),
                yaw_deg: f32_at(payload, o + 104) * RAD_TO_DEG,
                obj_id: payload[o + 120],
                refer_pt: payload[o + 121],
                dyn_flg: payload[o + 124],
                obj_type: payload[o + 127],
                life_cycle: u16_at(payload, o + 130),
                obj_unq_id: u32_at(payload, o + 143),
                bsd: payload[o + 171] as i8,
                lca: payload[o + 172] as i8,
                rcta: payload[o + 173] as i8,
                dow: payload[o + 174] as i8,
                rcw: payload[o + 175] as i8,
                fcta: payload[o + 176] as i8,
                rctb: payload[o + 177] as i8,
                fctb: payload[o + 178] as i8,
            }
        })
        .collect()
}

fn f32_at(data: &[u8], o: usize) -> f32 {
    f32::from_le_bytes([data[o], data[o + 1], data[o + 2], data[o + 3]])
}

fn u16_at(data: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([data[o], data[o + 1]])
}

fn u32_at(data: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([data[o], data[o + 1], data[o + 2], data[o + 3]])
}
