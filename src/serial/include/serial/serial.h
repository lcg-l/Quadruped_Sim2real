/*!
 * \file serial/serial.h
 * \author  William Woodall <wjwwood@gmail.com>
 * \author  John Harrison   <ash.gti@gmail.com>
 * \version 0.1
 *
 * \section LICENSE
 *
 * The MIT License
 *
 * Copyright (c) 2012 William Woodall
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * \section DESCRIPTION
 *
 * 此文件提供与串口交互的跨平台接口。
 */

#ifndef SERIAL_H
#define SERIAL_H

#include <limits>
#include <vector>
#include <string>
#include <cstring>
#include <sstream>
#include <exception>
#include <stdexcept>
#include <serial/v8stdint.h>

#define THROW(exceptionClass, message) throw exceptionClass(__FILE__, \
__LINE__, (message) )

namespace serial {

/*! 定义串口支持的数据位数枚举。 */
typedef enum {
  fivebits = 5,
  sixbits = 6,
  sevenbits = 7,
  eightbits = 8
} bytesize_t;

/*! 定义串口支持的奇偶校验类型枚举。 */
typedef enum {
  parity_none = 0,
  parity_odd = 1,
  parity_even = 2,
  parity_mark = 3,
  parity_space = 4
} parity_t;

/*! 定义串口支持的停止位类型枚举。 */
typedef enum {
  stopbits_one = 1,
  stopbits_two = 2,
  stopbits_one_point_five
} stopbits_t;

/*! 定义串口支持的流控类型枚举。 */
typedef enum {
  flowcontrol_none = 0,
  flowcontrol_software,
  flowcontrol_hardware
} flowcontrol_t;

/*! 串口超时配置结构体，时间单位为毫秒。将字节间超时设为 Timeout::max() 可禁用该超时。 */
struct Timeout {
#ifdef max
# undef max
#endif
  static uint32_t max() {return std::numeric_limits<uint32_t>::max();}
  /*! 根据单一绝对超时时间生成 Timeout 结构体的便捷函数。
   * \param timeout 调用读写操作后允许等待的毫秒数。
   * \return 表示该简单超时配置的 Timeout 结构体。 */
  static Timeout simpleTimeout(uint32_t timeout) {
    return Timeout(max(), timeout, 0, timeout, 0);
  }

  /*! 相邻接收字节之间允许等待的毫秒数。 */
  uint32_t inter_byte_timeout;
  /*! 调用 read 后允许等待的固定毫秒数。 */
  uint32_t read_timeout_constant;
  /*! 调用 read 后，按请求字节数计算等待时间的乘数。 */
  uint32_t read_timeout_multiplier;
  /*! 调用 write 后允许等待的固定毫秒数。 */
  uint32_t write_timeout_constant;
  /*! 调用 write 后，按请求字节数计算等待时间的乘数。 */
  uint32_t write_timeout_multiplier;

  explicit Timeout (uint32_t inter_byte_timeout_=0,
                    uint32_t read_timeout_constant_=0,
                    uint32_t read_timeout_multiplier_=0,
                    uint32_t write_timeout_constant_=0,
                    uint32_t write_timeout_multiplier_=0)
  : inter_byte_timeout(inter_byte_timeout_),
    read_timeout_constant(read_timeout_constant_),
    read_timeout_multiplier(read_timeout_multiplier_),
    write_timeout_constant(write_timeout_constant_),
    write_timeout_multiplier(write_timeout_multiplier_)
  {}
};

/*! 提供可移植串口接口的类。 */
class Serial {
public:
  /*! 创建 Serial 对象。指定端口时立即打开，否则保持关闭，直到调用 serial::Serial::open。
   * \param port 串口地址字符串，例如 Windows 的 COM1 或 Linux 的 /dev/ttyS0。
   * \param baudrate 表示波特率的无符号 32 位整数。
   * \param timeout 定义超时条件的 serial::Timeout 结构体。
   * \param bytesize 每次传输的数据位数，默认 eightbits，可选 fivebits、sixbits、sevenbits、eightbits。
   * \param parity 奇偶校验，默认 parity_none，可选 parity_none、parity_odd、parity_even。
   * \param stopbits 停止位数，默认 stopbits_one，可选 stopbits_one、stopbits_one_point_five、stopbits_two。
   * \param flowcontrol 流控，默认 flowcontrol_none，可选 flowcontrol_none、flowcontrol_software、flowcontrol_hardware。
   * \throw serial::PortNotOpenedException
   * \throw serial::IOException
   * \throw std::invalid_argument */
  Serial (const std::string &port = "",
          uint32_t baudrate = 9600,
          Timeout timeout = Timeout(),
          bytesize_t bytesize = eightbits,
          parity_t parity = parity_none,
          stopbits_t stopbits = stopbits_one,
          flowcontrol_t flowcontrol = flowcontrol_none);

  /*! 析构函数。 */
  virtual ~Serial ();

  /*! 端口已设置且尚未打开时打开串口。构造时已提供端口则无需显式调用 open。
   * \see Serial::Serial
   * \throw std::invalid_argument
   * \throw serial::SerialException
   * \throw serial::IOException */
  void
  open ();

  /*! 获取串口打开状态。
   * \return 已打开返回 true，否则返回 false。 */
  bool
  isOpen () const;

  /*! 关闭串口。 */
  void
  close ();

  /*! 返回缓冲区中的字符数量。 */
  size_t
  available ();

  /*! 阻塞到串口可读，或经过 read_timeout_constant 毫秒。返回时端口可读则为 true，否则因超时或 select 中断返回 false。 */
  bool
  waitReadable ();

  /*! 按当前串口设置阻塞相当于传输 count 个字符的时间。可配合 waitReadable 从端口读取较大的数据块。 */
  void
  waitByteTimes (size_t count);

  /*! 从串口读取指定字节数到给定缓冲区。满足请求字节数、发生超时或出现异常时返回。正常读满时返回值等于请求大小；超时时返回已读字节数而不抛异常。超时分为字节间超时和总超时：前者限制相邻接收字节的间隔，后者等于读取超时乘数乘请求字节数再加固定超时，计时从本次 read 开始。其他异常会直接抛出。
   * \param buffer 至少具有请求大小的 uint8_t 数组。
   * \param size 请求读取的字节数。
   * \return 实际读取字节数。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException */
  size_t
  read (uint8_t *buffer, size_t size);

  /*! 从串口读取指定字节数到缓冲区。
   * \param buffer uint8_t 向量的引用。
   * \param size 请求读取的字节数。
   * \return 实际读取字节数。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException */
  size_t
  read (std::vector<uint8_t> &buffer, size_t size = 1);

  /*! 从串口读取指定字节数到缓冲区。
   * \param buffer 字符串引用。
   * \param size 请求读取的字节数。
   * \return 实际读取字节数。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException */
  size_t
  read (std::string &buffer, size_t size = 1);

  /*! 从串口读取指定字节数，并返回包含数据的字符串。
   * \param size 请求读取的字节数。
   * \return 从端口读取的数据字符串。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException */
  std::string
  read (size_t size = 1);

  /*! 从串口读取一行，或读到指定分隔符为止。
   * \param buffer 保存数据的字符串引用。
   * \param size 单行最大长度，默认 65536（2^16）。
   * \param eol 行结束匹配字符串。
   * \return 实际读取字节数。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException */
  size_t
  readline (std::string &buffer, size_t size = 65536, std::string eol = "\n");

  /*! 从串口读取一行，或读到指定分隔符为止。
   * \param size 单行最大长度，默认 65536（2^16）。
   * \param eol 行结束匹配字符串。
   * \return 读取到的行字符串。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException */
  std::string
  readline (size_t size = 65536, std::string eol = "\n");

  /*! 读取多行直到串口超时，要求超时配置大于零。
   * \param size 所有行合计最大长度，默认 65536（2^16）。
   * \param eol 行结束匹配字符串。
   * \return 包含各行的 vector<string>。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException */
  std::vector<std::string>
  readlines (size_t size = 65536, std::string eol = "\n");

  /*! 向串口写入数据。
   * \param data 待写数据缓冲区。
   * \param size 要从缓冲区写入的字节数。
   * \return 实际写入串口的字节数。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException
   * \throw serial::IOException */
  size_t
  write (const uint8_t *data, size_t size);

  /*! 向串口写入字符串。
   * \param data 待写数据的常量引用。
   * \return 实际写入串口的字节数。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException
   * \throw serial::IOException */
  size_t
  write (const std::vector<uint8_t> &data);

  /*! 向串口写入字符串。
   * \param data 待写数据的常量引用。
   * \return 实际写入串口的字节数。
   * \throw serial::PortNotOpenedException
   * \throw serial::SerialException
   * \throw serial::IOException */
  size_t
  write (const std::string &data);

  /*! 设置串口标识。
   * \param port 串口地址常量字符串引用，例如 Windows 的 COM1 或 Linux 的 /dev/ttyS0。
   * \throw std::invalid_argument */
  void
  setPort (const std::string &port);

  /*! 获取串口标识。
   * \see Serial::setPort
   * \throw std::invalid_argument */
  std::string
  getPort () const;

  /*! 通过 Timeout 结构体设置读写超时。字节间超时 inter_byte_timeout 限制相邻接收字节之间的毫秒间隔，设为零可防止发生字节间超时。总超时等于请求字节数乘相应乘数，再加固定超时；读写各有独立的固定项和乘数。若读取无论请求多少字节都需一秒超时，可设 read_timeout_constant=1000、read_timeout_multiplier=0。两种超时可同时使用，任一种满足就返回，以平衡响应速度和效率。读写完成、超时或出现异常时结束调用。总超时为零表示非阻塞模式。
   * \param timeout 包含字节间超时和读写超时固定项、乘数的 serial::Timeout 结构体。
   * \see serial::Timeout */
  void
  setTimeout (Timeout &timeout);

  /*! 设置读写超时。 */
  void
  setTimeout (uint32_t inter_byte_timeout, uint32_t read_timeout_constant,
              uint32_t read_timeout_multiplier, uint32_t write_timeout_constant,
              uint32_t write_timeout_multiplier)
  {
    Timeout timeout(inter_byte_timeout, read_timeout_constant,
                    read_timeout_multiplier, write_timeout_constant,
                    write_timeout_multiplier);
    return setTimeout(timeout);
  }

  /*! 获取读取超时配置。
   * \return 包含字节间超时及读写超时固定项、乘数的 Timeout 结构体。
   * \see Serial::setTimeout */
  Timeout
  getTimeout () const;

  /*! 设置串口波特率。支持值因系统而异，常见值包括 110、300、600、1200、2400、4800、9600、14400、19200、28800、38400、56000、57600、115200；部分串口还支持 128000、153600、230400、256000、460800、500000、921600。
   * \param baudrate 串口波特率整数。
   * \throw std::invalid_argument */
  void
  setBaudrate (uint32_t baudrate);

  /*! 获取串口波特率。
   * \return 串口波特率整数。
   * \see Serial::setBaudrate
   * \throw std::invalid_argument */
  uint32_t
  getBaudrate () const;

  /*! 设置串口数据位数。
   * \param bytesize 默认 eightbits，可选 fivebits、sixbits、sevenbits、eightbits。
   * \throw std::invalid_argument */
  void
  setBytesize (bytesize_t bytesize);

  /*! 获取串口数据位数。
   * \see Serial::setBytesize
   * \throw std::invalid_argument */
  bytesize_t
  getBytesize () const;

  /*! 设置串口奇偶校验。
   * \param parity 默认 parity_none，可选 parity_none、parity_odd、parity_even。
   * \throw std::invalid_argument */
  void
  setParity (parity_t parity);

  /*! 获取串口奇偶校验方式。
   * \see Serial::setParity
   * \throw std::invalid_argument */
  parity_t
  getParity () const;

  /*! 设置串口停止位。
   * \param stopbits 默认 stopbits_one，可选 stopbits_one、stopbits_one_point_five、stopbits_two。
   * \throw std::invalid_argument */
  void
  setStopbits (stopbits_t stopbits);

  /*! 获取串口停止位。
   * \see Serial::setStopbits
   * \throw std::invalid_argument */
  stopbits_t
  getStopbits () const;

  /*! 设置串口流控。
   * \param flowcontrol 默认 flowcontrol_none，可选 flowcontrol_none、flowcontrol_software、flowcontrol_hardware。
   * \throw std::invalid_argument */
  void
  setFlowcontrol (flowcontrol_t flowcontrol);

  /*! 获取串口流控方式。
   * \see Serial::setFlowcontrol
   * \throw std::invalid_argument */
  flowcontrol_t
  getFlowcontrol () const;

  /*! 清空输入和输出缓冲区。 */
  void
  flush ();

  /*! 仅清空输入缓冲区。 */
  void
  flushInput ();

  /*! 仅清空输出缓冲区。 */
  void
  flushOutput ();

  /*! 发送 RS-232 中断信号，参见 tcsendbreak(3)。 */
  void
  sendBreak (int duration);

  /*! 设置中断信号电平，默认 true。 */
  void
  setBreak (bool level = true);

  /*! 设置 RTS 握手线电平，默认 true。 */
  void
  setRTS (bool level = true);

  /*! 设置 DTR 握手线电平，默认 true。 */
  void
  setDTR (bool level = true);

  /*! 阻塞直到 CTS、DSR、RI、CD 发生变化或被其他事件中断。等待出错时可抛异常；返回后可查询这些线路状态。可用时通过 ioctl 使用 TIOCMIWAIT（主要在 Linux），分辨率小于 ±1 ms，最佳约 ±0.2 ms；否则使用约 ±2 ms 的轮询方式。
   * \return 线路变化返回 true，其他情况返回 false。
   * \throw SerialException */
  bool
  waitForChange ();

  /*! 返回 CTS 线路当前状态。 */
  bool
  getCTS ();

  /*! 返回 DSR 线路当前状态。 */
  bool
  getDSR ();

  /*! 返回 RI 线路当前状态。 */
  bool
  getRI ();

  /*! 返回 CD 线路当前状态。 */
  bool
  getCD ();

private:
  // 禁用拷贝构造函数。
  Serial(const Serial&);
  Serial& operator=(const Serial&);

  // 使用私有实现指针模式，d_pointer 指向内部实现。
  class SerialImpl;
  SerialImpl *pimpl_;

  // 作用域锁类型。
  class ScopedReadLock;
  class ScopedWriteLock;

  // 公共读取辅助函数。
  size_t
  read_ (uint8_t *buffer, size_t size);
  // 公共写入辅助函数。
  size_t
  write_ (const uint8_t *data, size_t length);

};

class SerialException : public std::exception
{
  // 禁用拷贝构造函数。
  SerialException& operator=(const SerialException&);
  std::string e_what_;
public:
  SerialException (const char *description) {
      std::stringstream ss;
      ss << "SerialException " << description << " failed.";
      e_what_ = ss.str();
  }
  SerialException (const SerialException& other) : e_what_(other.e_what_) {}
  virtual ~SerialException() throw() {}
  virtual const char* what () const throw () {
    return e_what_.c_str();
  }
};

class IOException : public std::exception
{
  // 禁用拷贝构造函数。
  IOException& operator=(const IOException&);
  std::string file_;
  int line_;
  std::string e_what_;
  int errno_;
public:
  explicit IOException (std::string file, int line, int errnum)
    : file_(file), line_(line), errno_(errnum) {
      std::stringstream ss;
#if defined(_WIN32) && !defined(__MINGW32__)
      char error_str [1024];
      strerror_s(error_str, 1024, errnum);
#else
      char * error_str = strerror(errnum);
#endif
      ss << "IO Exception (" << errno_ << "): " << error_str;
      ss << ", file " << file_ << ", line " << line_ << ".";
      e_what_ = ss.str();
  }
  explicit IOException (std::string file, int line, const char * description)
    : file_(file), line_(line), errno_(0) {
      std::stringstream ss;
      ss << "IO Exception: " << description;
      ss << ", file " << file_ << ", line " << line_ << ".";
      e_what_ = ss.str();
  }
  virtual ~IOException() throw() {}
  IOException (const IOException& other) : line_(other.line_), e_what_(other.e_what_), errno_(other.errno_) {}

  int getErrorNumber () const { return errno_; }

  virtual const char* what () const throw () {
    return e_what_.c_str();
  }
};

class PortNotOpenedException : public std::exception
{
  // 禁用拷贝构造函数。
  const PortNotOpenedException& operator=(PortNotOpenedException);
  std::string e_what_;
public:
  PortNotOpenedException (const char * description)  {
      std::stringstream ss;
      ss << "PortNotOpenedException " << description << " failed.";
      e_what_ = ss.str();
  }
  PortNotOpenedException (const PortNotOpenedException& other) : e_what_(other.e_what_) {}
  virtual ~PortNotOpenedException() throw() {}
  virtual const char* what () const throw () {
    return e_what_.c_str();
  }
};

/*! 描述串口设备的结构体。 */
struct PortInfo {

  /*! 串口地址，可传入 Serial 构造函数。 */
  std::string port;

  /*! 设备提供时，返回便于阅读的串口设备描述。 */
  std::string description;

  /*! 硬件编号，例如 USB 串口的 VID:PID；不可用时为 n/a。 */
  std::string hardware_id;

};

/* 列出系统可用串口，每个端口使用 serial::PortInfo 表示。
 * \return serial::PortInfo 向量。 */
std::vector<PortInfo>
list_ports();

} // 命名空间结束：serial

#endif
