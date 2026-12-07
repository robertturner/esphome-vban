#pragma once
#include "esphome.h"
#include "playback_engine.h"
#include "rate_servo.h"
#include <esp_system.h>
#include <esp_idf_version.h>

#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#include "esphome/core/preferences.h"
#endif

#include <lwip/sockets.h>
#include <arpa/inet.h>
#include <fcntl.h>

#include <functional>
#include <stdint.h>
#include <cstring>
#include <vector>
#include <algorithm>
#include <memory>
#include <cmath>
#include <mutex>
#include <atomic>

namespace esphome {
namespace vban_receiver {

static const uint8_t VBAN_SR_16000 = 8;
static const uint8_t VBAN_SR_48000 = 3;

class VBanPacket
{
public:
  #define VBAN_HEADER_SIZE            (4 + 1 + 1 + 1 + 1 + 16)
  #define VBAN_STREAM_NAME_SIZE       16
  #define VBAN_PROTOCOL_MAX_SIZE      1464
  #define VBAN_DATA_MAX_SIZE          (VBAN_PROTOCOL_MAX_SIZE - VBAN_HEADER_SIZE)
  #define VBAN_CHANNELS_MAX_NB        256
  #define VBAN_SAMPLES_MAX_NB         256


  #define VBAN_PACKET_MAX_SAMPLES 256  
  #define VBAN_PACKET_HEADER_BYTES 24  
  #define VBAN_PACKET_COUNTER_BYTES 4
  #define VBAN_PACKET_MAX_LEN_BYTES (VBAN_PACKET_HEADER_BYTES + VBAN_PACKET_COUNTER_BYTES + VBAN_PACKET_MAX_SAMPLES*2)

  #define VBAN_SR_MASK                0x1F
  #define VBAN_SR_MAXNUMBER           21
  inline constexpr static long VBanSRList[VBAN_SR_MAXNUMBER]=
  {
    6000, 12000, 24000, 48000, 96000, 192000, 384000,
    8000, 16000, 32000, 64000, 128000, 256000, 512000,
    11025, 22050, 44100, 88200, 176400, 352800, 705600
  };

  enum VBanSampleRates
  {
    SAMPLE_RATE_6000_HZ,
    SAMPLE_RATE_12000_HZ,
    SAMPLE_RATE_24000_HZ,
    SAMPLE_RATE_48000_HZ,
    SAMPLE_RATE_96000_HZ,
    SAMPLE_RATE_192000_HZ,
    SAMPLE_RATE_384000_HZ,
    SAMPLE_RATE_8000_HZ,
    SAMPLE_RATE_16000_HZ,
    SAMPLE_RATE_32000_HZ,
    SAMPLE_RATE_64000_HZ,
    SAMPLE_RATE_128000_HZ,
    SAMPLE_RATE_256000_HZ,
    SAMPLE_RATE_512000_HZ,
    SAMPLE_RATE_11025_HZ,
    SAMPLE_RATE_22050_HZ,
    SAMPLE_RATE_44100_HZ,
    SAMPLE_RATE_88200_HZ,
    SAMPLE_RATE_176400_HZ,
    SAMPLE_RATE_352800_HZ,
    SAMPLE_RATE_705600_HZ
  };


  #define VBAN_PROTOCOL_MASK          0xE0
  enum VBanProtocol
  {
    VBAN_PROTOCOL_AUDIO         =   0x00,
    VBAN_PROTOCOL_SERIAL        =   0x20,
    VBAN_PROTOCOL_TXT           =   0x40,
    VBAN_PROTOCOL_UNDEFINED_1   =   0x80,
    VBAN_PROTOCOL_UNDEFINED_2   =   0xA0,
    VBAN_PROTOCOL_UNDEFINED_3   =   0xC0,
    VBAN_PROTOCOL_UNDEFINED_4   =   0xE0
  };

  #define VBAN_BIT_RESOLUTION_MASK    0x07
  enum VBanBitResolution
  {
    VBAN_BITFMT_8_INT = 0,
    VBAN_BITFMT_16_INT,
    VBAN_BITFMT_24_INT,
    VBAN_BITFMT_32_INT,
    VBAN_BITFMT_32_FLOAT,
    VBAN_BITFMT_64_FLOAT,
    VBAN_BITFMT_12_INT,
    VBAN_BITFMT_10_INT,
    VBAN_BIT_RESOLUTION_MAX
  };

  inline constexpr static int VBanBitResolutionSize[VBAN_BIT_RESOLUTION_MAX]
  {
    1, 2, 3, 4, 4, 8
  };

  #define VBAN_RESERVED_MASK          0x08

  #define VBAN_CODEC_MASK             0xF0
  enum VBanCodec
  {
    VBAN_CODEC_PCM              =   0x00,
    VBAN_CODEC_VBCA             =   0x10,
    VBAN_CODEC_VBCV             =   0x20,
    VBAN_CODEC_UNDEFINED_3      =   0x30,
    VBAN_CODEC_UNDEFINED_4      =   0x40,
    VBAN_CODEC_UNDEFINED_5      =   0x50,
    VBAN_CODEC_UNDEFINED_6      =   0x60,
    VBAN_CODEC_UNDEFINED_7      =   0x70,
    VBAN_CODEC_UNDEFINED_8      =   0x80,
    VBAN_CODEC_UNDEFINED_9      =   0x90,
    VBAN_CODEC_UNDEFINED_10     =   0xA0,
    VBAN_CODEC_UNDEFINED_11     =   0xB0,
    VBAN_CODEC_UNDEFINED_12     =   0xC0,
    VBAN_CODEC_UNDEFINED_13     =   0xD0,
    VBAN_CODEC_UNDEFINED_14     =   0xE0,
    VBAN_CODEC_USER             =   0xF0
  };


  /********************************************************
   *              TEXT SUB PROTOCOL                       *
   ********************************************************/

  #define VBAN_BPS_MASK           0xE0
  #define VBAN_BPS_MAXNUMBER      25
  inline constexpr static long VBanBPSList[VBAN_BPS_MAXNUMBER] =
  {
      0,      110,    150,    300,    600,
      1200,   2400,   4800,   9600,   14400,
      19200,  31250,  38400,  57600,  115200,
      128000, 230400, 250000, 256000, 460800,
      921600,1000000,1500000,2000000, 3000000
  };

  #define VBAN_DATATYPE_MASK          0x07
  #define VBAN_DATATYPE_MAXNUMBER     1
  enum VBanDataTypeList
  {
      VBAN_DATATYPE_8BITS = 0
  };

  #define VBAN_STREAMTYPE_MASK        0xF0
  enum VBanStreamType
  {
      VBAN_TXT_ASCII          =   0x00,
      VBAN_TXT_UTF8           =   0x10,
      VBAN_TXT_WCHAR          =   0x20,
      VBAN_TXT_UNDEFINED_3    =   0x30,
      VBAN_TXT_UNDEFINED_4    =   0x40,
      VBAN_TXT_UNDEFINED_5    =   0x50,
      VBAN_TXT_UNDEFINED_6    =   0x60,
      VBAN_TXT_UNDEFINED_7    =   0x70,
      VBAN_TXT_UNDEFINED_8    =   0x80,
      VBAN_TXT_UNDEFINED_9    =   0x90,
      VBAN_TXT_UNDEFINED_10   =   0xA0,
      VBAN_TXT_UNDEFINED_11   =   0xB0,
      VBAN_TXT_UNDEFINED_12   =   0xC0,
      VBAN_TXT_UNDEFINED_13   =   0xD0,
      VBAN_TXT_UNDEFINED_14   =   0xE0,
      VBAN_TXT_USER           =   0xF0
  };

  struct VBanHeaderCodec
  {
    VBanHeaderCodec() : sample_rate(0), num_samples(0), num_channels(0), sample_format(0) { }
    
    uint8_t     sample_rate;                          /* SR index (see SRList above) */
    uint8_t     num_samples;                         /* nb sample per frame (1 to 256) */
    uint8_t     num_channels;                         /* nb channel (1 to 256) */
    uint8_t     sample_format;  

    unsigned getNumChannels() const { return num_channels + 1; }

    unsigned getSampleRate() const 
    {
      unsigned vbanSampleRateIdx = sample_rate & VBAN_SR_MASK;
      return VBanSRList[vbanSampleRateIdx];
    }

    VBanProtocol getProtocol() const { return (VBanProtocol)(sample_rate & VBAN_PROTOCOL_MASK); }

    VBanBitResolution getBitrate() const { return (VBanBitResolution)(sample_format & VBAN_BIT_RESOLUTION_MASK); }
  };

  struct VBanHeader
  {
      char        preamble[4];                               /* contains 'V' 'B', 'A', 'N' */
      VBanHeaderCodec codecInfo;
      char        stream_name[VBAN_STREAM_NAME_SIZE];  /* stream name */
  } ;

  static const uint16_t DefaultPort = 6980;

  VBanPacket(const uint8_t *data, int len) : headerStart(data), pktLen(len)
  { }

  inline bool checkValid() const
  {
    // Up to 256 frames per packet (1052 bytes for 16-bit stereo); the protocol
    // caps a packet at VBAN_PROTOCOL_MAX_SIZE.
    if (pktLen <= (VBAN_PACKET_HEADER_BYTES + VBAN_PACKET_COUNTER_BYTES) || (pktLen > VBAN_PROTOCOL_MAX_SIZE))
        return false;
    if (strncmp("VBAN", (char*)headerStart, 4) != 0)
        return false;
    return true;
  }

  const int16_t * getSamplesData(int *sampleCnt = 0) const
  {
    uint16_t vban_rx_data_bytes = pktLen - (VBAN_PACKET_HEADER_BYTES + VBAN_PACKET_COUNTER_BYTES);
    uint16_t vban_rx_sample_count = vban_rx_data_bytes / 2;
    if (sampleCnt)
        *sampleCnt = vban_rx_sample_count;
    return (int16_t*)&headerStart[VBAN_PACKET_HEADER_BYTES + VBAN_PACKET_COUNTER_BYTES];
  }

  const VBanHeader & getHeader() const { return *((const VBanHeader *)headerStart); }

  std::string getStreamName() const
  {
    const VBanHeader &header = getHeader();
    char stream_name[sizeof(header.stream_name) + 1];
    strncpy(stream_name, header.stream_name, sizeof(header.stream_name));
    stream_name[sizeof(header.stream_name)] = '\0';
    return std::string(stream_name);
  }
  void getStreamName(std::string &name) const
  {
    const VBanHeader &header = getHeader();
	name.resize(sizeof(header.stream_name));
    strncpy(name.data(), header.stream_name, sizeof(header.stream_name));
    name.resize(strlen(name.c_str()));
  }
  bool checkStreamName(const char *name) const
  {
	const VBanHeader &header = getHeader();
	return ::strncmp(name, header.stream_name, sizeof(header.stream_name)) == 0;
  }

  unsigned getNumChannels() const { return getHeader().codecInfo.getNumChannels(); }

  unsigned getSampleRate() const { return getHeader().codecInfo.getSampleRate(); }

  VBanProtocol getProtocol() const { return getHeader().codecInfo.getProtocol(); }

  VBanBitResolution getBitrate() const { return getHeader().codecInfo.getBitrate(); }

  uint32_t getFrameNum() const {
    return ((uint32_t) headerStart[VBAN_PACKET_HEADER_BYTES])
		   | ((uint32_t) headerStart[VBAN_PACKET_HEADER_BYTES+1] << 8)
		   | ((uint32_t) headerStart[VBAN_PACKET_HEADER_BYTES+2] << 16)
		   | ((uint32_t) headerStart[VBAN_PACKET_HEADER_BYTES+3] << 24);	  
  }
private:
  const uint8_t *headerStart;
  int pktLen;
};

class VBANReceiver : public PollingComponent {
 public: 
  void set_listen_port(uint16_t port) { listen_port_ = port; }
  void set_stream_name(const std::string name) { stream_name_ = std::move(name); }
  void set_src_ip(const std::string src_ip) { src_ip_ = network::IPAddress(src_ip); }
  void set_idle_timeout_ms(uint32_t ms) { idle_timeout_ms_ = ms; }
  void set_target_latency_ms(uint32_t ms) { target_latency_ms_ = ms; }
  uint32_t get_target_latency_ms() const { return target_latency_ms_; }
  // Main-loop side of a runtime change (the target_latency number): the socket
  // task applies it, restarting the output if it is playing.
  void request_target_latency_ms(uint32_t ms) {
	target_latency_ms_ = ms;
	pending_target_ms_.store(ms);
  }
  void set_servo_time_constant(float seconds) { servo_time_constant_s_ = seconds; }
  void set_max_correction_ppm(float ppm) { max_correction_ppm_ = ppm; }
  void set_dout_pin(int dout_pin) { dout_pin_ = (gpio_num_t)dout_pin; }
  void set_mclk_pin(int mclk_pin) { mclk_pin_ = (gpio_num_t)mclk_pin; }
  void set_bclk_pin(int bclk_pin) { bclk_pin_ = (gpio_num_t)bclk_pin; }
  void set_lrclk_pin(int lrclk_pin) { lrclk_pin_ = (gpio_num_t)lrclk_pin; }
#ifdef USE_TEXT_SENSOR
  void set_streamname_sensor(text_sensor::TextSensor *streamname_info) { streamname_info_ = streamname_info; }
  void set_src_ip_sensor(text_sensor::TextSensor *src_ip_info) { src_ip_info_ = src_ip_info; }
#endif  // USE_TEXT_SENSOR
#ifdef USE_SENSOR
  void set_samplerate_sensor(sensor::Sensor *samplerate_info) { samplerate_info_ = samplerate_info; }
  void set_buffer_fill_sensor(sensor::Sensor *s) { buffer_fill_sensor_ = s; }
  void set_rate_correction_sensor(sensor::Sensor *s) { rate_correction_sensor_ = s; }
  void set_underruns_sensor(sensor::Sensor *s) { underruns_sensor_ = s; }
  void set_overruns_sensor(sensor::Sensor *s) { overruns_sensor_ = s; }
  void set_packets_lost_sensor(sensor::Sensor *s) { packets_lost_sensor_ = s; }
#endif  // USE_SENSOR


  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void setup() override {	
    sock_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock_ < 0) {
      ESP_LOGE("vban_rx", "socket() failed: errno=%d", errno);
      mark_failed();
      return;
    }

    int reuse = 1;
    ::setsockopt(sock_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    struct sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons(listen_port_);

    if (::bind(sock_, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
      ESP_LOGE("vban_rx", "bind(%d) failed: errno=%d", listen_port_, errno);
      ::close(sock_);
      sock_ = -1;
      mark_failed();
      return;
    }

	PlaybackEngine::Pins pins;
	pins.dout = dout_pin_;
	pins.mclk = mclk_pin_;
	pins.bclk = bclk_pin_;
	pins.ws = lrclk_pin_;
	engine_.set_pins(pins);
	engine_.set_target_latency_ms(target_latency_ms_);
	servo_.configure(servo_time_constant_s_, max_correction_ppm_);

	struct timeval timeout;
	timeout.tv_sec = 0;
	timeout.tv_usec = 50000;
	::setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

	// Priority below the EMAC rx task (15) and lwIP tcpip task (18): this task only
	// copies packets out of the socket, so it must never starve the network stack.
	xTaskCreate(socketTask_, "vban", 4096, this, SOCKET_TASK_PRIORITY, 0);

    ESP_LOGI("vban_rx", "Listening on UDP %d for VBAN stream '%s'", listen_port_, stream_name_.c_str());
  }
  
  // Entities are not thread-safe: the socket task only records changes, and they
  // are published from the main loop here.
  void loop() override {
	if (samplerate_dirty_.exchange(false)) {
#ifdef USE_SENSOR
	  if (samplerate_info_)
		samplerate_info_->publish_state(current_samplerate_.load());
#endif
	}
	if (text_dirty_.exchange(false)) {
	  std::string name, ip;
	  {
		std::lock_guard<std::mutex> lock(text_mutex_);
		name = pub_stream_name_;
		ip = pub_src_ip_;
	  }
#ifdef USE_TEXT_SENSOR
	  if (streamname_info_)
		streamname_info_->publish_state(name);
	  if (src_ip_info_)
		src_ip_info_->publish_state(ip);
#endif
	}
  }

  // Servo diagnostics, every update_interval.
  void update() override {
#ifdef USE_SENSOR
	if (buffer_fill_sensor_)
	  buffer_fill_sensor_->publish_state(fill_ms_.load());
	if (rate_correction_sensor_)
	  rate_correction_sensor_->publish_state(ppm_applied_.load());
	if (underruns_sensor_)
	  underruns_sensor_->publish_state(engine_.underruns());
	if (overruns_sensor_)
	  overruns_sensor_->publish_state(engine_.overruns());
	if (packets_lost_sensor_)
	  packets_lost_sensor_->publish_state(packets_lost_.load());
#endif
  }

  void dump_config() override {
    ESP_LOGCONFIG("vban_rx", "VBAN Receiver:");
    ESP_LOGCONFIG("vban_rx", "  Listen port: %d", listen_port_);
    ESP_LOGCONFIG("vban_rx", "  Idle timeout: %u ms", (unsigned) idle_timeout_ms_);
    ESP_LOGCONFIG("vban_rx", "  Socket: %s", sock_ >= 0 ? "OK" : "FAILED");
    ESP_LOGCONFIG("vban_rx", "  Raw packets received: %u", (unsigned) raw_packets_received_);
    ESP_LOGCONFIG("vban_rx", "  Packets received: %u", (unsigned) packets_received_);
    ESP_LOGCONFIG("vban_rx", "  Packets lost:     %u", (unsigned) packets_lost_.load());
	ESP_LOGCONFIG("vban_rx", "  Target latency:   %u ms", (unsigned) target_latency_ms_);
	ESP_LOGCONFIG("vban_rx", "  Servo: tau %.0f s (Kp %.1f ppm/ms, Ki %.3f ppm/(ms*s)), limit +/-%.0f ppm",
				  servo_time_constant_s_, servo_.kp(), servo_.ki(), max_correction_ppm_);
	ESP_LOGCONFIG("vban_rx", "  Underruns:        %u", (unsigned) engine_.underruns());
	ESP_LOGCONFIG("vban_rx", "  Overruns:         %u", (unsigned) engine_.overruns());
    ESP_LOGCONFIG("vban_rx", "  Out of order:     %u", (unsigned) packets_out_of_order_);
	ESP_LOGCONFIG("vban_rx", "  Playing: %s", playing() ? "YES" : "NO");
    ESP_LOGCONFIG("vban_rx", "  Current stream name: %s", current_stream_name_.c_str());
	ESP_LOGCONFIG("vban_rx", "  Current samplerate: %u", (unsigned) current_samplerate_.load());
	ESP_LOGCONFIG("vban_rx", "  ESP-IDF: %s", esp_get_idf_version());
  }
  
  bool playing() const { return playing_.load(); }

 protected:

  static void socketTask_(void *pvParams)
  {
	VBANReceiver *inst = static_cast<VBANReceiver*>(pvParams);
	inst->socketTask();
  }
  void socketTask()
  {
	sockBuff_.assign(2000, 0);
	current_stream_name_.reserve(16);

	struct sockaddr_in from;

    for (;;) {
      socklen_t fromlen = sizeof(from);
      int n = ::recvfrom(sock_, sockBuff_.data(), sockBuff_.size(), 0, (struct sockaddr *)&from, &fromlen);

	  if (n >= 0) {
		raw_packets_received_++;
		// Build from octets: casting sockaddr_in to ip_addr_t reads past it when lwIP has IPv6.
		const uint8_t *octets = (const uint8_t *) &from.sin_addr.s_addr;
		network::IPAddress from_ip(octets[0], octets[1], octets[2], octets[3]);

		if (!src_ip_.is_set() || src_ip_ == from_ip) {
		  VBanPacket packet(sockBuff_.data(), n);
		  if (packet.checkValid())
		    handle_packet_(packet, from_ip);
		  else
		    log_format_warning_("header", 0);
		}
	  }
	  else if (errno != EINPROGRESS && errno != EAGAIN && errno != EWOULDBLOCK) {
		ESP_LOGD("vban_rx", "Socket error, errno: %d", errno);
		vTaskDelay(1);
	  }

	  apply_pending_target_();

	  // Also covers a stream whose output failed to start, so its sensors clear.
	  if ((playing() || start_failed_) && (millis() - last_packet_ms_) > idle_timeout_ms_)
		stop_playback_();
	  if (playing())
		periodic_();
    }
	vTaskDelete(0);
  }

  // Socket task: take a target set from Home Assistant. The ring is sized for
  // the target, so a playing output is rebuilt and buffers up to the new one
  // (an audible gap of about the new target). The servo integral is kept.
  void apply_pending_target_() {
	const uint32_t ms = pending_target_ms_.exchange(0);
	if (ms == 0 || ms == engine_.target_latency_ms())
	  return;
	engine_.set_target_latency_ms(ms);
	if (!playing()) {
	  ESP_LOGI("vban_rx", "Target latency set to %u ms", (unsigned) ms);
	  return;
	}
	ESP_LOGI("vban_rx", "Restarting output: target latency changed to %u ms", (unsigned) ms);
	const uint32_t sr = engine_.sample_rate();
	engine_.stop();
	playing_ = false;
	start_playback_(sr);
  }

  bool handle_packet_(const VBanPacket &packet, const network::IPAddress &from_ip) {
	if (packet.getProtocol() != VBanPacket::VBAN_PROTOCOL_AUDIO) {
	  log_format_warning_("protocol", (unsigned)packet.getProtocol());
	  return false;
	}
	if (packet.getBitrate() != VBanPacket::VBAN_BITFMT_16_INT) {
	  log_format_warning_("format", (unsigned)packet.getBitrate());
	  return false;
	}
	if (packet.getNumChannels() != 2) {
	  log_format_warning_("channels", packet.getNumChannels());
	  return false;
	}
	if (!stream_name_.empty() && !packet.checkStreamName(stream_name_.c_str())) {
	  log_format_warning_("stream", 0);
	  return false;
	}
	int sample_count;
	const int16_t *pcm = packet.getSamplesData(&sample_count);
	if (sample_count <= 0 || (sample_count & 1) != 0) {
	  log_format_warning_("sample count", (unsigned) sample_count);
	  return false;
	}
	const uint32_t frames = (uint32_t) sample_count / 2;

	// While a stream is playing it owns the output: packets with another name
	// or from another host are ignored until it goes idle. (Restarting on every
	// alternate packet of two senders would just produce silence.)
	const bool same_stream = packet.checkStreamName(current_stream_name_.c_str()) && from_ip == current_src_ip_;
	if ((playing() || start_failed_) && !same_stream) {
	  log_format_warning_("stream (another stream is playing)", 0);
	  return false;
	}
	if (!same_stream) {
	  packet.getStreamName(current_stream_name_);
	  current_src_ip_ = from_ip;
	  publish_text_();
	}
	last_packet_ms_ = millis();

	// A new rate, or a sender restart (frame counter jumping by 32+ packets
	// either way), means a new timeline: rebuild the output and buffer back
	// up to the target.
	const unsigned sr = packet.getSampleRate();
	const uint32_t frame = packet.getFrameNum();
	int32_t diff = have_counter_ ? (int32_t) (frame - (last_frame_counter_ + 1)) : 0;
	if (playing()) {
	  const char *why = nullptr;
	  if (sr != engine_.sample_rate())
		why = "sample rate changed";
	  else if (diff <= -MAX_REORDER_PACKETS || diff >= MAX_GAP_PACKETS)
		why = "frame counter jumped (sender restarted)";
	  if (why != nullptr) {
		ESP_LOGI("vban_rx", "Restarting output: %s", why);
		engine_.stop();
		playing_ = false;
	  }
	}
	if (!playing()) {
	  if (!start_playback_(sr))
		return false;
	  diff = 0;
	}

	if (diff < 0) {
	  // Late or duplicate: its slot was already played or concealed.
	  packets_out_of_order_++;
	  return true;
	}
	if (diff > 0) {
	  packets_lost_ += (uint32_t) diff;
	  // Fill the gap so later audio keeps its place in the timeline; a gap
	  // longer than the buffer will have underrun anyway.
	  const uint64_t gap = (uint64_t) diff * frames;
	  if (gap <= (uint64_t) sr * engine_.target_latency_ms() / 1000)
		engine_.push_silence((uint32_t) gap);
	}
	have_counter_ = true;
	last_frame_counter_ = frame;
	packets_received_++;

	engine_.push((const uint8_t *) pcm, frames);
	return true;
  }

  // Runs in the socket task about once a second while playing.
  void periodic_() {
	const uint32_t now = millis();
	if (now - last_periodic_ms_ < 1000)
	  return;
	last_periodic_ms_ = now;

	// Every (re)start of audio, including after an underrun, gets re-aligned.
	const uint32_t resumes = engine_.resumes();
	if (resumes != last_resumes_) {
	  last_resumes_ = resumes;
	  align_pending_ = true;
	  set_locked_(false);
	}

	float fill_ms, window_s;
	const bool valid = engine_.take_fill_window(&fill_ms, &window_s);
	if (!valid) {
	  if (engine_.buffering())
		fill_ms_ = NAN;
	} else {
	  fill_ms_ = fill_ms;
	  servo_step_(fill_ms - (float) engine_.target_latency_ms(), window_s);
	}

	if (now - last_report_ms_ >= REPORT_INTERVAL_MS) {
	  last_report_ms_ = now;
	  const float fill = fill_ms_.load();
	  ESP_LOGI("vban_rx", "fill %.2f ms (err %+.2f), rate %+.1f ppm (I %+.1f), %s, underruns %u, overruns %u, lost %u",
			   fill, fill - (float) engine_.target_latency_ms(), ppm_applied_.load(), servo_.integral(),
			   locked_ ? "LOCKED" : (engine_.buffering() ? "buffering" : "tracking"),
			   (unsigned) engine_.underruns(), (unsigned) engine_.overruns(), (unsigned) packets_lost_.load());
	}
  }

  void servo_step_(float err_ms, float window_s) {
	const float frames_per_ms = engine_.sample_rate() / 1000.0f;

	// Large persistent error (or a fresh start): step the buffer instead of
	// slewing, which at 200 ppm would take 5 s per millisecond.
	if (fabsf(err_ms) > STEP_THRESHOLD_MS)
	  big_error_windows_++;
	else
	  big_error_windows_ = 0;
	const bool align = align_pending_ && fabsf(err_ms) > ALIGN_THRESHOLD_MS;
	if (align || big_error_windows_ >= STEP_AFTER_WINDOWS) {
	  ESP_LOGI("vban_rx", "%s: stepping buffer by %+.2f ms", align ? "Aligning" : "Large error", -err_ms);
	  engine_.request_adjust((int32_t) lroundf(err_ms * frames_per_ms));
	  align_pending_ = false;
	  big_error_windows_ = 0;
	  return;
	}
	align_pending_ = false;

	const float u = servo_.update(err_ms, window_s);
	// No deadband on the error; just skip re-tuning for changes below the
	// clock's resolution (APLL steps are ~0.4 ppm).
	if (fabsf(u - last_cmd_ppm_) >= ACTUATION_STEP_PPM) {
	  float applied;
	  if (engine_.tune_ppm(u, max_correction_ppm_, &applied)) {
		ppm_applied_ = applied;
		last_cmd_ppm_ = u;
	  }
	}

	if (fabsf(err_ms) < LOCK_THRESHOLD_MS) {
	  if (++lock_windows_ >= LOCK_AFTER_WINDOWS)
		set_locked_(true);
	} else {
	  lock_windows_ = 0;
	  if (fabsf(err_ms) > UNLOCK_THRESHOLD_MS)
		set_locked_(false);
	}
  }

  void set_locked_(bool locked) {
	if (locked == locked_)
	  return;
	locked_ = locked;
	if (!locked)
	  lock_windows_ = 0;
	ESP_LOGI("vban_rx", "Rate servo %s: fill %.2f ms, correction %+.1f ppm", locked ? "LOCKED" : "unlocked",
			 fill_ms_.load(), ppm_applied_.load());
  }


  void log_format_warning_(const char *field, unsigned value) {
    uint32_t now = millis();
    if (now - last_format_warning_ms_ < 1000)
	  return;
    last_format_warning_ms_ = now;

    ESP_LOGD("vban_rx", "Rejecting packet: unsupported %s=%u (expected stereo PCM16)", field, value);
  }

  bool start_playback_(unsigned sampleRate) {
	const uint32_t now = millis();
	if (start_failed_ && now - last_start_attempt_ms_ < 5000)
	  return false;
	last_start_attempt_ms_ = now;
	start_failed_ = !engine_.start(sampleRate);
	if (start_failed_)
	  return false;
	playing_ = true;
	have_counter_ = false;

	// Start at the last known clock mismatch rather than at zero.
	servo_.restart();
	last_cmd_ppm_ = servo_.integral();
	float applied;
	if (engine_.tune_ppm(last_cmd_ppm_, max_correction_ppm_, &applied))
	  ppm_applied_ = applied;
	last_resumes_ = engine_.resumes();
	align_pending_ = true;
	big_error_windows_ = 0;
	set_locked_(false);
	last_packet_ms_ = now;
	update_current_samplerate(sampleRate);
    ESP_LOGD("vban_rx", "Stream '%s' started", current_stream_name_.c_str());
	return true;
  }

  void stop_playback_() {
	engine_.stop();
	playing_ = false;
	start_failed_ = false;
	fill_ms_ = NAN;
	update_current_src_ip(network::IPAddress{});
	current_stream_name_.resize(0);
	publish_text_();
	update_current_samplerate(0);
    ESP_LOGD("vban_rx", "Stream idle");
  }

  void update_current_samplerate(uint32_t sr) {
	current_samplerate_ = sr;
	samplerate_dirty_ = true;
  }
  
  void update_current_src_ip(network::IPAddress current_src_ip) {
	  current_src_ip_ = std::move(current_src_ip);
	  publish_text_();
  }

  // Called from the socket task: hand the strings to loop() for publishing.
  void publish_text_() {
	char buf[network::IP_ADDRESS_BUFFER_SIZE];
	current_src_ip_.str_to(buf);  // "0.0.0.0" when idle, as before
	{
	  std::lock_guard<std::mutex> lock(text_mutex_);
	  pub_stream_name_ = current_stream_name_;
	  pub_src_ip_ = buf;
	}
	text_dirty_ = true;
  }

  static constexpr UBaseType_t SOCKET_TASK_PRIORITY = 12;
  static constexpr int32_t MAX_REORDER_PACKETS = 32;
  static constexpr int32_t MAX_GAP_PACKETS = 32;
  static constexpr uint32_t REPORT_INTERVAL_MS = 10000;

  PlaybackEngine engine_;
  std::atomic<bool> playing_{false};
  std::atomic<float> fill_ms_{NAN};
  bool have_counter_{false};
  bool start_failed_{false};
  uint32_t last_start_attempt_ms_{0};
  uint32_t last_periodic_ms_{0};
  uint32_t last_report_ms_{0};
  uint32_t target_latency_ms_{60};          // main loop's copy (config, number, dump_config)
  std::atomic<uint32_t> pending_target_ms_{0};  // main loop -> socket task, 0 = none

  // Rate servo state (socket task only, except the atomics).
  static constexpr float ALIGN_THRESHOLD_MS = 0.5f;
  static constexpr float STEP_THRESHOLD_MS = 5.0f;
  static constexpr uint32_t STEP_AFTER_WINDOWS = 3;
  static constexpr float LOCK_THRESHOLD_MS = 0.5f;
  static constexpr float UNLOCK_THRESHOLD_MS = 1.0f;
  static constexpr uint32_t LOCK_AFTER_WINDOWS = 30;
  static constexpr float ACTUATION_STEP_PPM = 0.1f;
  RateServo servo_;
  float servo_time_constant_s_{30.0f};
  float max_correction_ppm_{200.0f};
  float last_cmd_ppm_{0.0f};
  std::atomic<float> ppm_applied_{0.0f};
  uint32_t last_resumes_{0};
  uint32_t big_error_windows_{0};
  uint32_t lock_windows_{0};
  bool align_pending_{false};
  bool locked_{false};
  int sock_{-1};
  std::vector<uint8_t> sockBuff_;
  uint16_t listen_port_{6980};
  std::string stream_name_;
  std::string current_stream_name_;
  network::IPAddress src_ip_;
  network::IPAddress current_src_ip_;
  uint32_t idle_timeout_ms_{1500};
  uint32_t last_packet_ms_{0};
  uint32_t last_format_warning_ms_{0};
  uint32_t raw_packets_received_{0};
  uint32_t packets_received_{0};
  std::atomic<uint32_t> packets_lost_{0};
  uint32_t packets_out_of_order_{0};
  uint32_t last_frame_counter_{0};
  std::atomic<uint32_t> current_samplerate_{0};
  std::atomic<bool> samplerate_dirty_{false};
  std::atomic<bool> text_dirty_{false};
  std::mutex text_mutex_;
  std::string pub_stream_name_;
  std::string pub_src_ip_;
  gpio_num_t dout_pin_{(gpio_num_t)-1}, mclk_pin_{(gpio_num_t)-1}, bclk_pin_{(gpio_num_t)-1}, lrclk_pin_{(gpio_num_t)-1};

#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *streamname_info_{nullptr};
  text_sensor::TextSensor *src_ip_info_{nullptr};
#endif // USE_TEXT_SENSOR  
#ifdef USE_SENSOR
  sensor::Sensor *samplerate_info_{nullptr};
  sensor::Sensor *buffer_fill_sensor_{nullptr};
  sensor::Sensor *rate_correction_sensor_{nullptr};
  sensor::Sensor *underruns_sensor_{nullptr};
  sensor::Sensor *overruns_sensor_{nullptr};
  sensor::Sensor *packets_lost_sensor_{nullptr};
#endif // USE_SENSOR
};

#ifdef USE_NUMBER
// Target latency as a Home Assistant config entity. Starts from the YAML
// target_latency_ms, or from the last value set if restore_value is on.
class TargetLatencyNumber : public number::Number, public Component, public Parented<VBANReceiver> {
 public:
  void set_restore_value(bool restore) { restore_value_ = restore; }

  void setup() override {
	float value = (float) this->parent_->get_target_latency_ms();
	if (restore_value_) {
	  pref_ = this->make_entity_preference<float>();
	  float saved;
	  if (pref_.load(&saved) && saved >= this->traits.get_min_value() && saved <= this->traits.get_max_value())
		value = saved;
	}
	this->parent_->request_target_latency_ms((uint32_t) lroundf(value));
	this->publish_state(value);
  }

  void dump_config() override { LOG_NUMBER("", "VBAN Target Latency", this); }

 protected:
  void control(float value) override {
	this->parent_->request_target_latency_ms((uint32_t) lroundf(value));
	this->publish_state(value);
	if (restore_value_)
	  pref_.save(&value);
  }

  static constexpr const char *TAG = "vban_rx";
  bool restore_value_{true};
  ESPPreferenceObject pref_;
};
#endif  // USE_NUMBER

}  // namespace vban_receiver
}  // namespace esphome
