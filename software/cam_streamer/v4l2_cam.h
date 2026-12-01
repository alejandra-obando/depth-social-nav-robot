// Captura V4L2 directa con mmap (YUYV). Entrega solo el plano Y.
#pragma once
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <ctime>
#include <cstdint>
#include <string>
#include <vector>

class V4l2Cam {
 public:
  ~V4l2Cam() { close_dev(); }

  bool open_dev(const std::string& dev, int w, int h, int fps) {
    fd_ = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
    if (fd_ < 0) return false;
    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = w;
    fmt.fmt.pix.height = h;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0 || fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_YUYV ||
        int(fmt.fmt.pix.width) != w || int(fmt.fmt.pix.height) != h)
      return fail();
    w_ = w;
    h_ = h;
    v4l2_streamparm parm{};
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe = {1, uint32_t(fps)};
    ioctl(fd_, VIDIOC_S_PARM, &parm);  // mejor esfuerzo
    set_lighting_controls();
    v4l2_requestbuffers req{};
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd_, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) return fail();
    for (unsigned i = 0; i < req.count; i++) {
      v4l2_buffer b{};
      b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      b.memory = V4L2_MEMORY_MMAP;
      b.index = i;
      if (ioctl(fd_, VIDIOC_QUERYBUF, &b) < 0) return fail();
      void* p = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, b.m.offset);
      if (p == MAP_FAILED) return fail();
      maps_.push_back({p, b.length});
      if (ioctl(fd_, VIDIOC_QBUF, &b) < 0) return fail();
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd_, VIDIOC_STREAMON, &type) < 0) return fail();
    streaming_ = true;
    return true;
  }

  // Robustez ante cambios de iluminacion (mejor esfuerzo; controles verificados en la C270):
  //  - exposicion automatica (aperture priority) para seguir cambios lentos de luz;
  //  - exposure_dynamic_framerate = 0: la camara NO baja los fps en poca luz (sube ganancia);
  //  - compensacion de contraluz (persona delante de una ventana);
  //  - filtro antiparpadeo a 60 Hz (red electrica de Colombia, tubos fluorescentes/LED).
  void set_lighting_controls() {
    auto set = [&](uint32_t id, int32_t v) {
      v4l2_control ctl{};
      ctl.id = id;
      ctl.value = v;
      ioctl(fd_, VIDIOC_S_CTRL, &ctl);
    };
    set(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_APERTURE_PRIORITY);
    set(V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0);
    set(V4L2_CID_BACKLIGHT_COMPENSATION, 1);
    set(V4L2_CID_POWER_LINE_FREQUENCY, V4L2_CID_POWER_LINE_FREQUENCY_60HZ);
  }

  // Espera un cuadro hasta timeout_ms. Devuelve 1 = ok (y llenado), 0 = timeout, -1 = error.
  // t_ns: sello del driver si es CLOCK_MONOTONIC, si no, el instante actual.
  int read_gray(std::vector<uint8_t>& y, uint64_t& t_ns, int timeout_ms) {
    pollfd pfd{fd_, POLLIN, 0};
    int r = poll(&pfd, 1, timeout_ms);
    if (r == 0) return 0;
    if (r < 0) return errno == EINTR ? 0 : -1;
    if (pfd.revents & (POLLERR | POLLHUP)) return -1;
    v4l2_buffer b{};
    b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    b.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd_, VIDIOC_DQBUF, &b) < 0) return errno == EAGAIN ? 0 : -1;
    int ret = 0;
    if (!(b.flags & V4L2_BUF_FLAG_ERROR) && b.bytesused >= size_t(w_) * h_ * 2) {
      const uint8_t* src = static_cast<const uint8_t*>(maps_[b.index].first);
      y.resize(size_t(w_) * h_);
      for (size_t i = 0; i < y.size(); i++) y[i] = src[2 * i];
      if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
        t_ns = uint64_t(b.timestamp.tv_sec) * 1000000000ull + uint64_t(b.timestamp.tv_usec) * 1000ull;
      else
        t_ns = now_ns();
      ret = 1;
    }
    if (ioctl(fd_, VIDIOC_QBUF, &b) < 0) return -1;
    return ret;
  }

  void close_dev() {
    if (streaming_) {
      int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      ioctl(fd_, VIDIOC_STREAMOFF, &type);
      streaming_ = false;
    }
    for (auto& m : maps_) munmap(m.first, m.second);
    maps_.clear();
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }

  int width() const { return w_; }
  int height() const { return h_; }

  static uint64_t now_ns() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
  }

 private:
  bool fail() {
    close_dev();
    return false;
  }
  int fd_ = -1, w_ = 0, h_ = 0;
  bool streaming_ = false;
  std::vector<std::pair<void*, size_t>> maps_;
};
