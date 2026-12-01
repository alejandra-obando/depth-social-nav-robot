// Protocolo de cam_streamer. Debe coincidir con software/pc/protocolo.py.
//
// Todo en little-endian. Cada mensaje: [tipo:u8][len:u32] + payload (len bytes).
//
//   Canal de video (TCP, cam_streamer -> PC):
//     HELLO (1)  payload: JSON UTF-8 {"v":1,"cams":[{"id","name","w","h","fx","fy","cx","cy"},...]}
//                (fx/fy/cx/cy nulos si no se conocen)
//     FRAME (2)  payload: cam_id:u8, frame_id:u32, t_captura_ns:u64 (CLOCK_MONOTONIC), jpeg gris
//   Canal de control robot_core <-> PC (no lo usa cam_streamer; solo reserva los codigos):
//     STATE (3), CMD (4), EVENT (5)
//   Socket Unix local (cam_streamer <-> robot_core):
//     DEPTH (16)       streamer -> robot_core: t_captura_ns:u64, w:u16, h:u16, depth_scale:f32,
//                      w*h uint16 crudos (Z16)
//     CAM_SELECT (17)  robot_core -> streamer: cam_mask:u8 (bit0=d415, bit1=c270),
//                      fps_d415:u8, fps_c270:u8
#pragma once
#include <cstdint>
#include <cstring>
#include <vector>

namespace proto {

enum MsgType : uint8_t {
  HELLO = 1,
  FRAME = 2,
  STATE = 3,
  CMD = 4,
  EVENT = 5,
  DEPTH = 16,
  CAM_SELECT = 17,
};

enum CamId : uint8_t { CAM_D415 = 0, CAM_C270 = 1 };

constexpr size_t HEADER_LEN = 5;
constexpr size_t FRAME_PREFIX_LEN = 1 + 4 + 8;
constexpr size_t DEPTH_PREFIX_LEN = 8 + 2 + 2 + 4;

inline void put_u16(std::vector<uint8_t>& b, uint16_t v) {
  for (int i = 0; i < 2; i++) b.push_back(uint8_t(v >> (8 * i)));
}
inline void put_u32(std::vector<uint8_t>& b, uint32_t v) {
  for (int i = 0; i < 4; i++) b.push_back(uint8_t(v >> (8 * i)));
}
inline void put_u64(std::vector<uint8_t>& b, uint64_t v) {
  for (int i = 0; i < 8; i++) b.push_back(uint8_t(v >> (8 * i)));
}
inline void put_f32(std::vector<uint8_t>& b, float f) {
  uint32_t v;
  std::memcpy(&v, &f, 4);
  put_u32(b, v);
}
inline void put_header(std::vector<uint8_t>& b, uint8_t type, uint32_t len) {
  b.push_back(type);
  put_u32(b, len);
}
inline uint32_t get_u32(const uint8_t* p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}

}  // namespace proto
