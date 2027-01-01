#include <cassert>
#include <cstring>
#include <cstdint>
#include <string>
#include <vector>
#include <array>
#include "selfdrive/pandad/can_irq_diagnostics.h"
#include "selfdrive/pandad/panda_debug_log.h"

constexpr uint64_t SECOND = 1000000000ULL;
constexpr std::array<unsigned, 9> IRQS{19,20,22,63,64,66,74,75,77};
static can_irq_snapshot_t capture(unsigned slot) {
  can_irq_snapshot_t r{};
  r.magic=CAN_IRQ_SNAPSHOT_MAGIC; r.version=1; r.size=64; r.index=slot;
  r.flags=CAN_IRQ_SNAPSHOT_VALID; r.can_number=slot/3; r.irq=IRQS[slot];
  r.count=12001; r.limit=12000; r.fault=1U<<(slot/3+2); r.uptime_s=30;
  r.esr=0xff000013; r.msr=4; r.ier=0x8f0f; r.nvic_enabled=1;
  return r;
}
struct Model {
  CanIrqDiagnostics diag;
  uint64_t now=SECOND, last_read=0;
  unsigned calls=0;
  int failure=0;
  std::array<bool,9> ready{};
  std::vector<unsigned> slots;
  std::vector<std::string> reports;
  void tick(bool onroad=false, bool idle=true) {
    diag.observe_onroad(onroad);
    diag.poll(now,idle,[&](uint16_t slot,uint8_t *out,uint16_t bytes){
      assert(!onroad && idle); assert(!last_read || now-last_read>=SECOND);
      last_read=now; calls++; slots.push_back(slot);
      if(failure) return failure;
      if(slot==0xffff) { can_irq_snapshot_info_t info{CAN_IRQ_SNAPSHOT_MAGIC,1,64,9,1}; std::memcpy(out,&info,8);return 8; }
      assert(slot<9 && bytes==64);
      can_irq_snapshot_t r=ready[slot]?capture(slot):can_irq_snapshot_t{};
      std::memcpy(out,&r,64);return 64;
    },[&](const std::string &s){reports.push_back(s);});
    now+=SECOND;
  }
  void initial() {diag.observe_health(20,0,false);for(int i=0;i<10;i++)tick();assert(calls==10);}
};
static std::string first(unsigned irq=66) {
  char text[160]; std::snprintf(text,sizeof(text),
    "CAN IRQ rate first: irq=0x%08x fault=0x00000008 count=0x00002ee1 limit=0x00002ee0 window=0x00000000\n",irq);
  return text;
}
int main(int argc,char **argv) {
  assert(argc==2);const int test=std::stoi(argv[1]);
  if(test<8) {
    Model m;
    if(test==2) {
      m.ready[5]=true; m.diag.observe_health(20,8,false);
      for(int i=0;i<30;i++) { m.tick(); }
      assert(m.calls==10 && m.reports.size()==1);return 0;
    }
    m.initial();m.ready[5]=true;
    if(test==0 || test==1) {
      m.diag.observe_health(30,8,true);
      for(int i=0;i<20;i++) { m.tick(test==0,false); }
      assert(m.calls==10); // onroad or unknown/offroad context never probes
      m.tick(false,true); assert(m.calls==10); // forced Offroad, raw ignition ON
      m.diag.observe_health(31,8,false);
      for(int i=0;i<20;i++) { m.tick(); }
      assert(m.calls==13 && m.reports.size()==1);
      assert(m.slots[10]==3 && m.slots[11]==4 && m.slots[12]==5);
      for(int i=0;i<20;i++){m.diag.observe_health(32,8,false);m.diag.observe_debug_irq(66);m.tick();}
      assert(m.calls==13);return 0;
    }
    if(test==3) {
      m.diag.observe_health(30,8,false);m.diag.invalidate_health();m.tick();assert(m.calls==10);
      m.diag.observe_health(31,8,false);for(int i=0;i<3;i++) { m.tick(); }assert(m.calls==13);return 0;
    }
    if(test==4) {
      m.ready[5]=false;m.diag.observe_health(30,8,false);for(int i=0;i<3;i++) { m.tick(); }assert(m.calls==13);
      m.ready[4]=true;m.diag.observe_debug_irq(64);for(int i=0;i<10;i++) { m.tick(); }assert(m.calls==14);
      for(int i=0;i<20;i++){m.diag.observe_debug_irq(64);m.tick();}assert(m.calls==14);
      assert(m.reports.size()==1 && m.reports[0].find("irq=64")!=std::string::npos);return 0;
    }
    if(test==5) {
      m.diag.observe_health(30,8,false);m.failure=-7;m.tick();assert(m.calls==11);
      m.failure=0;m.diag.observe_health(1,8,false);m.diag.observe_debug_irq(66);
      for(int i=0;i<30;i++) { m.tick(); }assert(m.calls==11 && m.reports.size()==1);return 0;
    }
    if(test==6) {
      m.diag.observe_health(30,8,false);for(int i=0;i<3;i++) { m.tick(); }assert(m.calls==13);
      m.diag.observe_health(1,8,false);for(int i=0;i<12;i++) { m.tick(); }assert(m.calls==23);
      assert(m.reports.size()==2);return 0;
    }
    assert(test==7);m.diag.observe_health(30,1U<<28,false);m.diag.observe_debug_irq(65);
    for(int i=0;i<20;i++) { m.tick(); }assert(m.calls==10);return 0;
  }
  PandaDebugLog logs;logs.observe_uptime(10);
  std::vector<std::string> reports;std::vector<unsigned> irqs;
  auto report=[&](const std::string &s){assert(s.size()<1024);reports.push_back(s);};
  auto irq=[&](unsigned n){irqs.push_back(n);};
  auto replay=[&](uint64_t start=SECOND){for(int i=0;i<40;i++)logs.poll(start+i*100000000ULL,true,true,report);};
  if(test==8) {
    auto line=first();logs.append(line.substr(0,21),1,irq);assert(irqs.empty());
    logs.append(line.substr(21),2,irq);assert(irqs==std::vector<unsigned>{66});
    for(int i=0;i<20;i++) { logs.poll(SECOND+i,true,false,report); }assert(reports.empty());
    replay();assert(reports.size()==3);
    assert(reports[0].find("host_observed_ns=1 host_completed_ns=2")!=std::string::npos);
    assert(reports[0].find("replay_pass=1")!=std::string::npos && reports[1].find("replay_pass=2")!=std::string::npos);return 0;
  }
  if(test==9) {
    logs.append(first(),1,irq);logs.append(first(),2,irq);replay();assert(reports.size()==3);
    assert(reports.back().find("duplicate_lines=1")!=std::string::npos);return 0;
  }
  if(test==10) {
    logs.append(std::string(2000,'X'),1,irq);logs.append("\n"+first(),2,irq);replay();assert(irqs.size()==1);
    assert(reports.back().find("input_dropped=976")!=std::string::npos);
    assert(reports.back().find("partial_dropped_bytes=1024")!=std::string::npos);
    assert(reports.back().find("truncated_lines=1")!=std::string::npos);return 0;
  }
  if(test==11) {
    for(unsigned i=0;i<50;i++)logs.append("Temporary fault occurred: "+std::to_string(i)+"\n",i+1,irq);
    for(int i=0;i<60;i++)logs.poll(SECOND+i*100000000ULL,true,true,report);
    assert(reports.size()==65 && reports.back().find("queue_dropped=18")!=std::string::npos);return 0;
  }
  if(test==12) {
    logs.append(first(),1,irq);logs.append("CAN IRQ rate fi",2,irq);logs.observe_uptime(1);
    logs.append("rst: irq=0x00000040\n",3,irq);replay();assert(irqs.size()==1);
    assert(reports.size()==1 && reports[0].find("cleared_on_reset=1")!=std::string::npos);
    assert(reports[0].find("host_mcu_epoch=1")!=std::string::npos);return 0;
  }
  if(test==13) {
    logs.append(first(),1,irq);replay(PandaDebugLog::RETAIN_NS+SECOND);
    assert(reports.size()==1 && reports[0].find("expired=1")!=std::string::npos);return 0;
  }
  if(test==14) {
    logs.append("CAN IRQ rate first: irq=0x00000042",1,irq);logs.finish(2,report);
    assert(irqs.empty() && reports.size()==2 && reports[0].find("complete=0")!=std::string::npos);
    assert(reports[1].find("closing=1")!=std::string::npos);return 0;
  }
  if(test==16) {
    logs.append("CAN IRQ rate fi",1,irq);
    logs.poll(PandaDebugLog::RETAIN_NS+1,false,false,report);
    logs.append("rst: irq=0x00000042\n",PandaDebugLog::RETAIN_NS+2,irq);
    logs.finish(PandaDebugLog::RETAIN_NS+3,report);
    assert(irqs.empty() && reports.size()==1 && reports[0].find("expired_partials=1")!=std::string::npos);return 0;
  }
  if(test==17) {
    const std::string line=std::string(CAN_SERVICE_DEBUG_PREFIX)+" slot=0x00000002 timer_us=0x000000ff esr=0xff000023 post_msr=0x00000000\n";
    for(char c:line)logs.append(std::string(1,c),1,irq);
    logs.append(line,2,irq); // Identical second MCU pass is deduplicated.
    logs.poll(SECOND,false,false,report);assert(reports.empty() && irqs.empty());
    replay(2*SECOND);
    assert(reports.size()==3 && reports[0].find("CAN service replay v=1")!=std::string::npos);
    assert(reports.back().find("duplicate_lines=1")!=std::string::npos);return 0;
  }
  if(test==18) {
    const std::string core=std::string(CAN_SERVICE_DEBUG_PREFIX)+" slot=0x00000007 kind=0x00000002 timer_us=0x000000ff\n";
    const std::string profile=std::string(CAN_SERVICE_DEBUG_PREFIX)+" stage_profile=0x00000001 slot=0x00000007 controller=0x00000002 bus=0x00000000 n=0x00000020 safety_max=0x00000014\n";
    for(char c:core+profile)logs.append(std::string(1,c),1,irq);
    logs.append(core+profile,2,irq);
    replay(2*SECOND);
    assert(irqs.empty());
    bool seen_core=false,seen_profile=false;
    for(const auto &r:reports){seen_core|=r.find("kind=0x00000002")!=std::string::npos;seen_profile|=r.find("stage_profile=")!=std::string::npos;}
    assert(seen_core && seen_profile && reports.back().find("duplicate_lines=2")!=std::string::npos);return 0;
  }
  assert(test==15);logs.append(first(),1,irq);replay();auto count=reports.size();
  for(int i=0;i<1000;i++)logs.poll(5*SECOND+i*1000000ULL,true,true,report);
  assert(reports.size()==count); // repeated draw/health ticks cannot replay endlessly
  logs.poll(6*SECOND,false,false,report);logs.poll(7*SECOND,true,true,report);assert(reports.size()==count);
}
