#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include "selfdrive/pandad/can_irq_diagnostics.h"
#include "selfdrive/pandad/panda_debug_log.h"
constexpr unsigned USBPACKET_MAX_SIZE=64;
namespace cereal::PandaState { enum class PandaType { DOS, TRES, CUATRO }; }
static std::vector<std::string> messages;
static unsigned errors=0;
static void warning(const char *,const char *message){messages.emplace_back(message);}
#define LOGW(...) warning(__VA_ARGS__)
#define LOGE_100(...) (++errors)
struct Handle {
 std::string data;
 size_t offset=0;
 unsigned calls=0;
 int failure=0;
 int control_read(uint8_t req,uint16_t,uint16_t,unsigned char *out,uint16_t capacity){
   assert(req==0xb6 && capacity<=64);calls++;
   if(failure)return failure;
   auto n=std::min(size_t(capacity),data.size()-offset);
   std::memcpy(out,data.data()+offset,n);offset+=n;return n;
 }
};
class Panda {
public:
 cereal::PandaState::PandaType hw_type=cereal::PandaState::PandaType::DOS;
 Handle io;
 Handle *handle=&io;
 CanIrqDiagnostics can_irq_diagnostics;
 PandaDebugLog debug_log;
 std::string serial_read(int);
 void forward_debug_logs(uint64_t,bool,bool,const std::string &);
 void finish_debug_logs(uint64_t);
};
#include "debug_reader_under_test.h"
int main(int argc,char **argv){
 assert(argc==2);int test=std::stoi(argv[1]);Panda p;
 if(test<=2){
   p.io.data=std::string(4096,'x');
   if(test==1)p.hw_type=cereal::PandaState::PandaType::TRES;
   if(test==2)p.hw_type=cereal::PandaState::PandaType::CUATRO;
   auto text=p.serial_read(0);
   assert(text.size()==(test==0?1024U:4096U));
   assert(p.io.calls==(test==0?16U:65U));
   if(test==0){text+=p.serial_read(0);text+=p.serial_read(0);text+=p.serial_read(0);assert(text==p.io.data);}
   return 0;
 }
 if(test==3){p.io.failure=-7;assert(p.serial_read(0).empty() && p.io.calls==1);return 0;}
 if(test==4){p.io.failure=65;assert(p.serial_read(0).empty() && errors==1);return 0;}
 p.debug_log.observe_uptime(10);
 p.io.data="CAN IRQ rate first: irq=0x00000042 fault=0x00000008 count=0x00002ee1 limit=0x00002ee0 window=0x00000000\n";
 if(test==6)p.hw_type=cereal::PandaState::PandaType::TRES;
 p.forward_debug_logs(1,false,false,p.serial_read(0));assert(messages.empty());
 p.forward_debug_logs(1000000000ULL,true,true,"");
 assert(messages.size()==(test==5?1U:0U));
 p.finish_debug_logs(2000000000ULL);
 assert(messages.size()==(test==5?2U:0U));
 p.finish_debug_logs(3000000000ULL);assert(messages.size()==(test==5?2U:0U));
}
