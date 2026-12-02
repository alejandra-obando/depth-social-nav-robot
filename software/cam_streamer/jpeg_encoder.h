// Grey JPEG compression with the classic libjpeg API (libjpeg-turbo, same SIMD).
#pragma once
#include <stdio.h>  // jpeglib.h needs FILE/size_t

#include <jpeglib.h>
#include <csetjmp>
#include <cstdint>
#include <cstdlib>
#include <vector>

class JpegEncoder {
 public:
  explicit JpegEncoder(int quality) : quality_(quality) {}
  ~JpegEncoder() { free(buf_); }
  JpegEncoder(const JpegEncoder&) = delete;
  JpegEncoder& operator=(const JpegEncoder&) = delete;

  // gray: w*h bytes. Returns false on failure.
  bool encode(const uint8_t* gray, int w, int h, std::vector<uint8_t>& out) {
    jpeg_compress_struct cinfo;
    ErrMgr jerr;
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = [](j_common_ptr ci) { longjmp(reinterpret_cast<ErrMgr*>(ci->err)->jb, 1); };
    if (setjmp(jerr.jb)) {
      jpeg_destroy_compress(&cinfo);
      return false;
    }
    jpeg_create_compress(&cinfo);
    jpeg_mem_dest(&cinfo, &buf_, &size_);  // reuses buf_ if it is big enough
    cinfo.image_width = w;
    cinfo.image_height = h;
    cinfo.input_components = 1;
    cinfo.in_color_space = JCS_GRAYSCALE;
    jpeg_set_defaults(&cinfo);
    jpeg_set_quality(&cinfo, quality_, TRUE);
    cinfo.dct_method = JDCT_IFAST;
    jpeg_start_compress(&cinfo, TRUE);
    while (cinfo.next_scanline < cinfo.image_height) {
      JSAMPROW row = const_cast<JSAMPROW>(gray + size_t(cinfo.next_scanline) * w);
      jpeg_write_scanlines(&cinfo, &row, 1);
    }
    jpeg_finish_compress(&cinfo);
    out.assign(buf_, buf_ + size_);
    jpeg_destroy_compress(&cinfo);
    return true;
  }

 private:
  struct ErrMgr {
    jpeg_error_mgr pub;
    jmp_buf jb;
  };
  int quality_;
  unsigned char* buf_ = nullptr;
  unsigned long size_ = 0;
};
