// cam_streamer: owner of the cameras. No ROS, no OpenCV.
//  - D415 (librealsense2): color 640x480 YUYV 30 fps (Y plane) + depth 424x240 Z16 6 fps
//  - C270 (V4L2 mmap): 640x480 YUYV 30 fps (Y plane)
//  - Video (TCP, one client): HELLO + FRAME (grey JPEG), only the latest frame.
//  - Local (Unix socket): DEPTH to robot_core, CAM_SELECT from robot_core.
// Protocol in protocol.h.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>

#include <atomic>
#include <chrono>
#include <algorithm>
#include <condition_variable>
#include <csignal>
#include <cstdarg>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <regex>
#include <sstream>
#include <thread>

#include "jpeg_encoder.h"
#include "protocol.h"
#include "v4l2_cam.h"

#ifdef HAVE_REALSENSE
#include <librealsense2/rs.hpp>
#endif

using namespace std::chrono_literals;

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int) { g_stop = 1; }

// ---------------------------------------------------------------- configuration
struct Config {
  int port = 5600;
  std::string sock_path = "/tmp/cam_streamer.sock";
  int quality = 50;
  bool half = false;  // decimate 2x2 -> 320x240
  std::string c270_dev = "/dev/cam_rear";
  std::string c270_intrinsics;  // optional YAML/JSON with fx, fy, cx, cy
  bool synthetic = false;       // synthetic cameras (tests without hardware)
};

static void log(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void log(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  fprintf(stderr, "[cam_streamer] ");
  vfprintf(stderr, fmt, ap);
  fprintf(stderr, "\n");
  va_end(ap);
}

// ---------------------------------------------------------------- "latest frame" slot
// N slots; put() replaces what is pending in that slot; take() returns the oldest one (by .t).
template <class T, size_t N>
class Latest {
 public:
  void put(size_t i, T&& v) {
    {
      std::lock_guard<std::mutex> l(m_);
      slot_[i] = std::move(v);
      full_[i] = true;
    }
    cv_.notify_one();
  }
  bool take(T& out, int timeout_ms) {
    std::unique_lock<std::mutex> l(m_);
    if (!cv_.wait_for(l, std::chrono::milliseconds(timeout_ms), [&] { return any(); })) return false;
    int best = -1;
    for (size_t i = 0; i < N; i++)
      if (full_[i] && (best < 0 || slot_[i].t < slot_[best].t)) best = int(i);
    out = std::move(slot_[best]);
    full_[best] = false;
    return true;
  }
  void clear() {
    std::lock_guard<std::mutex> l(m_);
    for (size_t i = 0; i < N; i++) full_[i] = false;
  }

 private:
  bool any() const {
    for (size_t i = 0; i < N; i++)
      if (full_[i]) return true;
    return false;
  }
  std::mutex m_;
  std::condition_variable cv_;
  T slot_[N];
  bool full_[N] = {};
};

struct Encoded {
  uint8_t cam = 0;
  uint32_t id = 0;
  uint64_t t = 0;
  std::vector<uint8_t> jpeg;
};
struct DepthMsg {
  uint64_t t = 0;
  uint16_t w = 0, h = 0;
  float scale = 0;
  std::vector<uint8_t> data;
};
struct Intrinsics {
  bool known = false;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  int w = 0, h = 0;
};

// ---------------------------------------------------------------- shared state
struct Ctx {
  Config cfg;
  Latest<Encoded, 2> out;
  Latest<DepthMsg, 1> depth;
  std::atomic<bool> video_client{false}, local_client{false};
  std::atomic<int> cam_mask{1};  // by default only the D415 at 25 fps
  std::atomic<int> fps[2] = {25, 25};
  std::mutex intr_m;
  Intrinsics intr[2];
  std::atomic<uint64_t> sent_frames[2] = {}, sent_bytes[2] = {};
};

static uint64_t now_ns() { return V4l2Cam::now_ns(); }

// ---------------------------------------------------------------- frame processing
// One instance per camera, used only from that camera's capture thread.
class CamPipeline {
 public:
  CamPipeline(Ctx& c, uint8_t cam) : c_(c), cam_(cam), enc_(c.cfg.quality) {}

  void on_gray(const uint8_t* y, int w, int h, uint64_t t_ns) {
    uint32_t id = counter_++;
    if (!c_.video_client.load() || !(c_.cam_mask.load() & (1 << cam_))) return;
    // decimation by accumulator over a nominal 30 fps capture
    acc_ += std::min(c_.fps[cam_].load(), 30) / 30.0;
    if (acc_ < 1.0) return;
    acc_ -= 1.0;
    if (c_.cfg.half) {
      int w2 = w / 2, h2 = h / 2;
      small_.resize(size_t(w2) * h2);
      for (int r = 0; r < h2; r++) {
        const uint8_t* a = y + size_t(2 * r) * w;
        const uint8_t* b = a + w;
        uint8_t* d = &small_[size_t(r) * w2];
        for (int x = 0; x < w2; x++)
          d[x] = uint8_t((a[2 * x] + a[2 * x + 1] + b[2 * x] + b[2 * x + 1] + 2) >> 2);
      }
      y = small_.data();
      w = w2;
      h = h2;
    }
    Encoded e;
    e.cam = cam_;
    e.id = id;
    e.t = t_ns;
    if (!enc_.encode(y, w, h, e.jpeg)) {
      log("JPEG failed cam %d", cam_);
      return;
    }
    c_.out.put(cam_, std::move(e));
  }

 private:
  Ctx& c_;
  uint8_t cam_;
  JpegEncoder enc_;
  uint32_t counter_ = 0;
  double acc_ = 1.0;
  std::vector<uint8_t> small_;
};

// ---------------------------------------------------------------- capture threads
static void sleep_interruptible(int ms) {
  for (int i = 0; i < ms / 50 && !g_stop; i++) std::this_thread::sleep_for(50ms);
}

// The C270 is only opened, and so only draws power, while CAM_SELECT asks for it: the Pi's USB has
// no margin to spare. The D415 is always on because it also provides the depth.
static void c270_thread(Ctx& c) {
  CamPipeline pipe(c, proto::CAM_C270);
  std::vector<uint8_t> y;
  auto wanted = [&] { return (c.cam_mask.load() & (1 << proto::CAM_C270)) != 0; };
  while (!g_stop) {
    if (!wanted()) {
      sleep_interruptible(50);
      continue;
    }
    V4l2Cam cam;
    if (!cam.open_dev(c.cfg.c270_dev, 640, 480, 30)) {
      log("C270: could not open %s, retrying in 2 s", c.cfg.c270_dev.c_str());
      sleep_interruptible(2000);
      continue;
    }
    log("C270 open (%s)", c.cfg.c270_dev.c_str());
    int bad = 0;
    while (!g_stop && wanted()) {
      uint64_t t = 0;
      int r = cam.read_gray(y, t, 200);
      if (r < 0) break;
      if (r == 1) {
        bad = 0;
        pipe.on_gray(y.data(), cam.width(), cam.height(), t);
      } else if (++bad > 25) {  // ~5 s without frames
        break;
      }
    }
    log(wanted() ? "C270: closed or without frames" : "C270: off, no longer requested");
  }
}

#ifdef HAVE_REALSENSE
static void d415_thread(Ctx& c) {
  CamPipeline pipe(c, proto::CAM_D415);
  while (!g_stop) {
    try {
      rs2::pipeline p;
      rs2::config cfg;
      cfg.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_YUYV, 30);
      cfg.enable_stream(RS2_STREAM_DEPTH, 424, 240, RS2_FORMAT_Z16, 6);
      rs2::pipeline_profile prof = p.start(cfg);
      // Robustness to lighting changes on the colour sensor (best effort):
      // AE on, no fps drop in low light, backlight compensation and 60 Hz anti-flicker.
      for (auto&& s : prof.get_device().query_sensors()) {
        if (!s.is<rs2::color_sensor>()) continue;
        auto opt = [&](rs2_option o, float v) {
          try {
            if (s.supports(o)) s.set_option(o, v);
          } catch (const rs2::error& e) {
            log("D415: option %s not applied (%s)", rs2_option_to_string(o), e.what());
          }
        };
        opt(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1.f);
        opt(RS2_OPTION_AUTO_EXPOSURE_PRIORITY, 0.f);
        opt(RS2_OPTION_BACKLIGHT_COMPENSATION, 1.f);
        opt(RS2_OPTION_POWER_LINE_FREQUENCY, 2.f);  // 0 off, 1 50 Hz, 2 60 Hz, 3 auto
      }
      auto ci = prof.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>().get_intrinsics();
      float scale = prof.get_device().first<rs2::depth_sensor>().get_depth_scale();
      {
        std::lock_guard<std::mutex> l(c.intr_m);
        c.intr[proto::CAM_D415] = {true, ci.fx, ci.fy, ci.ppx, ci.ppy, ci.width, ci.height};
      }
      log("D415 started (depth_scale=%.6f)", scale);
      unsigned long long last_c = ~0ull, last_d = ~0ull;
      int idle = 0;
      std::vector<uint8_t> y;
      while (!g_stop) {
        rs2::frameset fs;
        if (!p.try_wait_for_frames(&fs, 200)) {
          if (++idle > 25) throw std::runtime_error("no frames");
          continue;
        }
        idle = 0;
        uint64_t t = now_ns();  // arrival in our code, same clock as the rest
        rs2::video_frame col = fs.get_color_frame();
        if (col && col.get_frame_number() != last_c) {
          last_c = col.get_frame_number();
          const uint8_t* d = static_cast<const uint8_t*>(col.get_data());
          int w = col.get_width(), h = col.get_height();
          y.resize(size_t(w) * h);
          for (size_t i = 0; i < y.size(); i++) y[i] = d[2 * i];
          pipe.on_gray(y.data(), w, h, t);
        }
        rs2::depth_frame dep = fs.get_depth_frame();
        if (dep && dep.get_frame_number() != last_d) {
          last_d = dep.get_frame_number();
          if (c.local_client.load()) {
            DepthMsg m;
            m.t = t;
            m.w = uint16_t(dep.get_width());
            m.h = uint16_t(dep.get_height());
            m.scale = scale;
            const uint8_t* d = static_cast<const uint8_t*>(dep.get_data());
            m.data.assign(d, d + size_t(m.w) * m.h * 2);
            c.depth.put(0, std::move(m));
          }
        }
      }
    } catch (const std::exception& e) {
      log("D415: %s, retrying in 2 s", e.what());
      sleep_interruptible(2000);
    }
  }
}
#endif

// Synthetic camera: a moving gradient, to test without hardware.
static void synthetic_thread(Ctx& c, uint8_t cam) {
  CamPipeline pipe(c, cam);
  std::vector<uint8_t> y(640 * 480);
  uint64_t next = now_ns();
  int k = 0;
  {
    std::lock_guard<std::mutex> l(c.intr_m);
    c.intr[cam] = {true, 600, 600, 320, 240, 640, 480};
  }
  while (!g_stop) {
    for (int r = 0; r < 480; r++)
      for (int x = 0; x < 640; x++) y[size_t(r) * 640 + x] = uint8_t(x + r / 2 + k * 4);
    pipe.on_gray(y.data(), 640, 480, now_ns());
    if (cam == proto::CAM_D415 && k % 5 == 0 && c.local_client.load()) {
      DepthMsg m;
      m.t = now_ns();
      m.w = 424;
      m.h = 240;
      m.scale = 0.001f;
      m.data.assign(size_t(424) * 240 * 2, 0);
      c.depth.put(0, std::move(m));
    }
    k++;
    next += 33333333ull;
    while (!g_stop && now_ns() < next) std::this_thread::sleep_for(1ms);
  }
}

// ---------------------------------------------------------------- network
static void set_timeout(int fd, int opt, int ms) {
  timeval tv{ms / 1000, (ms % 1000) * 1000};
  setsockopt(fd, SOL_SOCKET, opt, &tv, sizeof tv);
}

static bool send_all(int fd, const uint8_t* p, size_t n) {
  while (n > 0) {
    ssize_t r = send(fd, p, n, MSG_NOSIGNAL);
    if (r < 0) {
      if (errno == EINTR && !g_stop) continue;
      return false;  // includes timeout (EAGAIN): slow client -> dropped
    }
    p += r;
    n -= size_t(r);
  }
  return true;
}

static std::string json_num(double v, bool known) {
  if (!known) return "null";
  char b[48];
  snprintf(b, sizeof b, "%.4f", v);
  return b;
}

static std::string build_hello(Ctx& c) {
  std::lock_guard<std::mutex> l(c.intr_m);
  const char* names[2] = {"d415", "c270"};
  double s = c.cfg.half ? 0.5 : 1.0;
  std::ostringstream o;
  o << "{\"v\":1,\"jpeg_quality\":" << c.cfg.quality << ",\"cams\":[";
  for (int i = 0; i < 2; i++) {
    const Intrinsics& n = c.intr[i];
    int w = n.known ? n.w : 640, h = n.known ? n.h : 480;
    if (c.cfg.half) {
      w /= 2;
      h /= 2;
    }
    auto sc = [&](double v) { return c.cfg.half ? (v + 0.5) * s - 0.5 : v; };  // pixel centre
    o << (i ? "," : "") << "{\"id\":" << i << ",\"name\":\"" << names[i] << "\",\"w\":" << w
      << ",\"h\":" << h << ",\"fx\":" << json_num(n.fx * s, n.known)
      << ",\"fy\":" << json_num(n.fy * s, n.known) << ",\"cx\":" << json_num(sc(n.cx), n.known)
      << ",\"cy\":" << json_num(sc(n.cy), n.known) << "}";
  }
  o << "]}";
  return o.str();
}

static int listen_tcp(int port) {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  a.sin_port = htons(uint16_t(port));
  if (bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) < 0 || listen(fd, 2) < 0) {
    log("could not listen on port %d: %s", port, strerror(errno));
    close(fd);
    return -1;
  }
  return fd;
}

static int listen_unix(const std::string& path) {
  int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  sockaddr_un a{};
  a.sun_family = AF_UNIX;
  if (path.size() >= sizeof a.sun_path) {
    log("socket path too long");
    close(fd);
    return -1;
  }
  strcpy(a.sun_path, path.c_str());
  unlink(path.c_str());
  if (bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) < 0 || listen(fd, 1) < 0) {
    log("could not create %s: %s", path.c_str(), strerror(errno));
    close(fd);
    return -1;
  }
  return fd;
}

// Video sender: one client at a time; a new connection replaces the previous one.
static void video_thread(Ctx& c) {
  int lfd = listen_tcp(c.cfg.port);
  if (lfd < 0) {
    g_stop = 1;
    return;
  }
  log("video listening on TCP %d", c.cfg.port);
  int cfd = -1;
  std::vector<uint8_t> buf, vrx;
  auto drop = [&] {
    if (cfd >= 0) close(cfd);
    cfd = -1;
    c.video_client = false;
    log("video client disconnected");
  };
  while (!g_stop) {
    pollfd p[2] = {{lfd, POLLIN, 0}, {cfd, POLLIN | POLLRDHUP, 0}};
    if (poll(p, cfd >= 0 ? 2 : 1, 0) > 0) {
      if (p[0].revents & POLLIN) {
        int nfd = accept(lfd, nullptr, nullptr);
        if (nfd >= 0) {
          if (cfd >= 0) drop();
          vrx.clear();
          int one = 1, sb = 32 * 1024;
          setsockopt(nfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
          setsockopt(nfd, SOL_SOCKET, SO_SNDBUF, &sb, sizeof sb);
          set_timeout(nfd, SO_SNDTIMEO, 2000);
          std::string h = build_hello(c);
          buf.clear();
          proto::put_header(buf, proto::HELLO, uint32_t(h.size()));
          buf.insert(buf.end(), h.begin(), h.end());
          if (send_all(nfd, buf.data(), buf.size())) {
            cfd = nfd;
            c.out.clear();
            c.video_client = true;
            log("video client connected");
          } else {
            close(nfd);
          }
        }
      }
      if (cfd >= 0 && (p[1].revents & (POLLIN | POLLHUP | POLLERR | POLLRDHUP))) {
        // The video client can only send CAM_SELECT (PC tools, e.g. calibrate.py).
        uint8_t tmp[64];
        ssize_t r = recv(cfd, tmp, sizeof tmp, MSG_DONTWAIT);
        if (r == 0 || (r < 0 && errno != EAGAIN && errno != EINTR)) {
          drop();
          vrx.clear();
        } else if (r > 0) {
          vrx.insert(vrx.end(), tmp, tmp + r);
          while (vrx.size() >= proto::HEADER_LEN) {
            uint32_t len = proto::get_u32(&vrx[1]);
            if (len > 1024) { vrx.clear(); drop(); break; }
            if (vrx.size() < proto::HEADER_LEN + len) break;
            const uint8_t* pl = &vrx[proto::HEADER_LEN];
            if (vrx[0] == proto::CAM_SELECT && len >= 3) {
              c.cam_mask = pl[0];
              c.fps[0] = pl[1];
              c.fps[1] = pl[2];
              log("CAM_SELECT (video) mask=%u fps_d415=%u fps_c270=%u", pl[0], pl[1], pl[2]);
            }
            vrx.erase(vrx.begin(), vrx.begin() + proto::HEADER_LEN + len);
          }
        }
      }
    }
    Encoded e;
    if (!c.out.take(e, 50)) continue;
    if (cfd < 0) continue;
    buf.clear();
    proto::put_header(buf, proto::FRAME, uint32_t(proto::FRAME_PREFIX_LEN + e.jpeg.size()));
    buf.push_back(e.cam);
    proto::put_u32(buf, e.id);
    proto::put_u64(buf, e.t);
    buf.insert(buf.end(), e.jpeg.begin(), e.jpeg.end());
    if (!send_all(cfd, buf.data(), buf.size())) {
      drop();
      continue;
    }
    c.sent_frames[e.cam]++;
    c.sent_bytes[e.cam] += e.jpeg.size();
  }
  if (cfd >= 0) close(cfd);
  close(lfd);
  c.video_client = false;
}

// Local socket with robot_core: DEPTH out, CAM_SELECT in.
static void local_thread(Ctx& c) {
  int lfd = listen_unix(c.cfg.sock_path);
  if (lfd < 0) return;  // without the local socket the video keeps working
  log("local listening on %s", c.cfg.sock_path.c_str());
  int cfd = -1;
  std::vector<uint8_t> rx, buf;
  auto drop = [&] {
    if (cfd >= 0) close(cfd);
    cfd = -1;
    rx.clear();
    c.local_client = false;
    c.depth.clear();
    log("robot_core disconnected");
  };
  while (!g_stop) {
    pollfd p[2] = {{lfd, POLLIN, 0}, {cfd, POLLIN, 0}};
    if (poll(p, cfd >= 0 ? 2 : 1, 50) > 0) {
      if (p[0].revents & POLLIN) {
        int nfd = accept(lfd, nullptr, nullptr);
        if (nfd >= 0) {
          if (cfd >= 0) drop();
          set_timeout(nfd, SO_SNDTIMEO, 1000);
          cfd = nfd;
          c.local_client = true;
          log("robot_core connected");
        }
      }
      if (cfd >= 0 && (p[1].revents & (POLLIN | POLLHUP | POLLERR))) {
        uint8_t tmp[256];
        ssize_t r = recv(cfd, tmp, sizeof tmp, MSG_DONTWAIT);
        if (r == 0 || (r < 0 && errno != EAGAIN && errno != EINTR)) {
          drop();
        } else if (r > 0) {
          rx.insert(rx.end(), tmp, tmp + r);
          while (rx.size() >= proto::HEADER_LEN) {
            uint32_t len = proto::get_u32(&rx[1]);
            if (len > 1024) {  // garbage: cut
              rx.clear();
              drop();
              break;
            }
            if (rx.size() < proto::HEADER_LEN + len) break;
            const uint8_t* pl = &rx[proto::HEADER_LEN];
            if (rx[0] == proto::CAM_SELECT && len >= 3) {
              c.cam_mask = pl[0];
              c.fps[0] = pl[1];
              c.fps[1] = pl[2];
              log("CAM_SELECT mask=%u fps_d415=%u fps_c270=%u", pl[0], pl[1], pl[2]);
            }
            rx.erase(rx.begin(), rx.begin() + proto::HEADER_LEN + len);
          }
        }
      }
    }
    DepthMsg d;
    if (cfd >= 0 && c.depth.take(d, 0)) {
      buf.clear();
      proto::put_header(buf, proto::DEPTH, uint32_t(proto::DEPTH_PREFIX_LEN + d.data.size()));
      proto::put_u64(buf, d.t);
      proto::put_u16(buf, d.w);
      proto::put_u16(buf, d.h);
      proto::put_f32(buf, d.scale);
      buf.insert(buf.end(), d.data.begin(), d.data.end());
      if (!send_all(cfd, buf.data(), buf.size())) drop();
    }
  }
  if (cfd >= 0) close(cfd);
  close(lfd);
  unlink(c.cfg.sock_path.c_str());
}

// ---------------------------------------------------------------- C270 intrinsics (YAML/JSON)
static bool read_intrinsics_file(const std::string& path, Intrinsics& out) {
  std::ifstream f(path);
  if (!f) return false;
  std::stringstream ss;
  ss << f.rdbuf();
  std::string s = ss.str();
  auto get = [&](const char* key, double& v) {
    std::regex re(std::string("[\"']?\\b") + key + "[\"']?\\s*[:=]\\s*(-?[0-9.eE+-]+)");
    std::smatch m;
    if (!std::regex_search(s, m, re)) return false;
    v = atof(m[1].str().c_str());
    return true;
  };
  double w = 640, h = 480;
  if (!(get("fx", out.fx) && get("fy", out.fy) && get("cx", out.cx) && get("cy", out.cy)))
    return false;
  get("width", w);
  get("height", h);
  out.w = int(w);
  out.h = int(h);
  out.known = true;
  return true;
}

// ---------------------------------------------------------------- main
static void usage() {
  fprintf(stderr,
          "usage: cam_streamer [--port 5600] [--socket /tmp/cam_streamer.sock] [--quality 50]\n"
          "                    [--half] [--c270-dev /dev/cam_rear] [--c270-intrinsics file]\n"
          "                    [--synthetic]\n");
}

int main(int argc, char** argv) {
  Ctx c;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : (usage(), exit(2), "") ; };
    if (a == "--port") c.cfg.port = atoi(next());
    else if (a == "--socket") c.cfg.sock_path = next();
    else if (a == "--quality") c.cfg.quality = std::max(1, std::min(100, atoi(next())));
    else if (a == "--half") c.cfg.half = true;
    else if (a == "--c270-dev") c.cfg.c270_dev = next();
    else if (a == "--c270-intrinsics") c.cfg.c270_intrinsics = next();
    else if (a == "--synthetic") c.cfg.synthetic = true;
    else {
      usage();
      return a == "-h" || a == "--help" ? 0 : 2;
    }
  }
  struct sigaction sa{};
  sa.sa_handler = on_signal;  // no SA_RESTART: interrupts poll/ioctl
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  signal(SIGPIPE, SIG_IGN);

  if (!c.cfg.c270_intrinsics.empty()) {
    if (read_intrinsics_file(c.cfg.c270_intrinsics, c.intr[proto::CAM_C270]))
      log("C270 intrinsics read from %s", c.cfg.c270_intrinsics.c_str());
    else
      log("could not read the C270 intrinsics from %s (sending nulls)", c.cfg.c270_intrinsics.c_str());
  }

  std::vector<std::thread> th;
  th.emplace_back(video_thread, std::ref(c));
  th.emplace_back(local_thread, std::ref(c));
  if (c.cfg.synthetic) {
    th.emplace_back(synthetic_thread, std::ref(c), uint8_t(proto::CAM_D415));
    th.emplace_back(synthetic_thread, std::ref(c), uint8_t(proto::CAM_C270));
  } else {
    th.emplace_back(c270_thread, std::ref(c));
#ifdef HAVE_REALSENSE
    th.emplace_back(d415_thread, std::ref(c));
#else
    log("built without librealsense2: D415 disabled");
#endif
  }

  uint64_t pf[2] = {}, pb[2] = {};
  auto t0 = std::chrono::steady_clock::now();
  while (!g_stop) {
    for (int i = 0; i < 100 && !g_stop; i++) std::this_thread::sleep_for(50ms);
    if (g_stop) break;
    auto t1 = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(t1 - t0).count();
    t0 = t1;
    for (int i = 0; i < 2; i++) {
      uint64_t f = c.sent_frames[i], b = c.sent_bytes[i];
      uint64_t df = f - pf[i], db = b - pb[i];
      log("%s: %.1f fps, mean jpeg %.1f KB%s", i ? "c270" : "d415", df / dt,
          df ? db / double(df) / 1024.0 : 0.0, c.video_client ? "" : " (no client)");
      pf[i] = f;
      pb[i] = b;
    }
  }
  log("closing");
  g_stop = 1;
  for (auto& t : th) t.join();
  return 0;
}
