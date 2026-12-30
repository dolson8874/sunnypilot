#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <string>
#include <libusb-1.0/libusb.h>
#include "selfdrive/pandad/can_irq_diagnostics.h"
static unsigned usb_calls;
static int usb_result;
static bool usb_valid;
static constexpr unsigned control_timeout_ms = 100;
extern "C" int LIBUSB_CALL libusb_control_transfer(libusb_device_handle *, uint8_t type, uint8_t request,
    uint16_t index, uint16_t parameter, unsigned char *, uint16_t length, unsigned int timeout) {
  usb_calls++;
  usb_valid = type==(LIBUSB_ENDPOINT_IN|LIBUSB_REQUEST_TYPE_VENDOR|LIBUSB_RECIPIENT_DEVICE) &&
              request==CAN_IRQ_SNAPSHOT_REQUEST && parameter==0 && (index==4||index==0xffff||index==RELAY_READBACK_SELECTOR) &&
              (length==8||length==64) && timeout==100;
  return usb_result;
}
class PandaUsbHandle {
public:
 bool connected=true,comms_healthy=true;
 libusb_device_handle *device=nullptr;
 int can_irq_diagnostic_read(uint16_t,unsigned char*,uint16_t);
};
#include "usb_diagnostic_under_test.h"
static can_irq_snapshot_t record(unsigned index) {
 can_irq_snapshot_t r{};
 r.magic=CAN_IRQ_SNAPSHOT_MAGIC;r.version=1;r.size=64;r.index=index;r.flags=7;
 r.can_number=index/3;r.irq=64;r.count=12001;r.limit=12000;r.window=17;
 r.uptime_s=1234;r.timer_us=0xfffffff0;r.ier=0xf0017;r.rf0r=0x1b;r.msr=0x123;r.esr=0x76543210;
 r.nvic_enabled=r.nvic_pending=1;r.fault=8;return r;
}
int main(int argc,char**argv) {
 assert(argc==2);int test=std::atoi(argv[1]);
 static_assert(sizeof(can_irq_snapshot_t)==64);
 if(test==24) {
  PandaUsbHandle usb;unsigned char data[64]{};usb_result=64;
  assert(usb.can_irq_diagnostic_read(RELAY_READBACK_SELECTOR,data,64)==64 && usb_calls==1 && usb_valid);
  assert(usb.connected && usb.comms_healthy); return 0;
 }
 if(test>=10 && test<=15) {
  PandaUsbHandle usb;unsigned char data[64]{};
  usb_result=test==10?-7:test==11?-4:test==12?-9:test==13?-1:64;
  if(test==14) {
   assert(usb.can_irq_diagnostic_read(4,data,63)==LIBUSB_ERROR_INVALID_PARAM && usb_calls==0);
  } else if(test==15) {
   usb.connected=false;assert(usb.can_irq_diagnostic_read(4,data,64)==LIBUSB_ERROR_NO_DEVICE && usb_calls==0);
  } else {
   assert(usb.can_irq_diagnostic_read(4,data,64)==usb_result && usb_calls==1 && usb_valid);
   assert(usb.connected && usb.comms_healthy);
  }
  return 0;
 }
 CanIrqDiagnostics monitor;
 monitor.observe_health(2000, 0, false);
 if(test>=20) {
  unsigned reads=0;std::vector<std::string> lines;
  auto read=[&](uint16_t,uint8_t *,uint16_t)->int { reads++;return -7; };
  auto report=[&](const std::string &line){lines.push_back(line);};
  for(uint64_t second=1;second<=40;second++) {
   monitor.observe_onroad(test==20 || test==22 || (test==23 && second>=2 && second<8));
   if(test==23 && second==10) monitor.observe_health(1, 0, false);
   monitor.poll(second*1000000000ULL,test!=20 && test!=21,read,report);
  }
  if(test<=22) assert(reads==0 && lines.empty());
  if(test==23) assert(reads==1 && lines.size()==1 && lines[0].find("optional_usb_suspended=1")!=std::string::npos);
  return 0;
 }
 unsigned reads=0,capabilities=0;std::vector<std::string> lines;
 bool reset=false;
 auto read=[&](uint16_t slot,uint8_t *out,uint16_t length)->int {
  reads++;
  if(test==3)return -7;
  if(slot==0xffff) {
   capabilities++;assert(length==8);
   if(test==0)return 0;
   can_irq_snapshot_info_t info{CAN_IRQ_SNAPSHOT_MAGIC,1,64,9,1};
   if(test==4)info.version=2;
   if(test==9){info.supported=0;info.capacity=0;}
   std::memcpy(out,&info,8);return 8;
  }
  assert(length==64 && slot<9);
  if(test==5 && slot==1)return 7; // incomplete exchange must stop optional EP0 traffic
  can_irq_snapshot_t r{};
  if(test==2||test==5||test==6||test==7||test==8||test>=17)if(slot==4) {
   r=record(slot);
   if(reset)r.uptime_s=2;
   if(test==7)r.index=5;
   if(test==8)r.flags=0xff;
  }
  if(test==16 && slot==4)r.rf0r=1; // malformed data is not an all-zero uncaptured record
  std::memcpy(out,&r,64);return 64;
 };
 auto report=[&](const std::string &line){assert(line.size()<640);lines.push_back(line);};
 for(uint64_t second=1;second<=40;second++) {
  if(test>=17) {
   // The offroad capture was already reported before this route opened.
   monitor.observe_onroad(second>=12 && (test!=19 || second<25 || second>=30));
   if(test==18 && second==20){monitor.observe_health(1, 0, false);reset=true;}
  }
  for(unsigned duplicate=0;duplicate<20;duplicate++) monitor.poll(second*1000000000ULL,true,read,report);
  if(test==6 && second==20){monitor.observe_health(1, 0, false);reset=true;}
 }
 assert(reads<=40);
 unsigned captures=0,errors=0;
 for(const auto &line:lines) {
  if(line.find("Panda CAN IRQ retained")!=std::string::npos) {
   captures++;assert(line.find("phase=before_handler")!=std::string::npos);
   assert(line.find("host_observed_ns=")!=std::string::npos);
   assert(line.find("can_controller_index=1 irq=64 fault=0x00000008 count=12001 limit=12000 window=17")!=std::string::npos);
   assert(line.find("rf0r=0x0000001b msr=0x00000123 esr=0x76543210")!=std::string::npos);
   assert(line.find("power_save=1 flipped=1")!=std::string::npos);
  }else errors++;
 }
 if(test==0||test==4||test==9)assert(reads==1 && errors==1 && captures==0);
 if(test==1)assert(reads==10 && lines.empty());
 if(test==2)assert(captures==1 && reads==10);
 if(test==5)assert(reads==3 && errors==1 && captures==0);
 if(test==3)assert(reads==1 && errors==1 && captures==0);
 if(test==6)assert(capabilities==2 && captures==2);
 if(test==7||test==8||test==16)assert(captures==0 && errors>=1 && errors<=2);
 if(test==17)assert(captures==2 && capabilities==1 && errors==0);
 if(test==18)assert(captures==2 && capabilities==1 && errors==0);
 if(test==19)assert(captures==3 && capabilities==1 && errors==0);
 if(test>=17) {
  assert(lines.front().find("host_onroad=0")!=std::string::npos);
  assert(lines.back().find("host_onroad=1")!=std::string::npos);
  assert(lines.back().find("source=offroad_cache")!=std::string::npos);
  assert(lines.front().find("host_observed_ns=6000000000")!=std::string::npos);
  assert(lines.back().find("host_observed_ns=6000000000")!=std::string::npos);
  assert(reads==10);
 }
 return 0;
}
