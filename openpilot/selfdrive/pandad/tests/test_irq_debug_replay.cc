#include <cassert>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>
#include <chrono>
#include "selfdrive/pandad/panda_debug_log.h"

static std::string replace(std::string s, const std::string &a, const std::string &b) {
  const auto p=s.find(a);assert(p!=std::string::npos);s.replace(p,a.size(),b);return s;
}
int main(int argc,char **argv) {
  assert(argc==3);const int test=std::stoi(argv[1]);std::ifstream file(argv[2]);
  std::string text((std::istreambuf_iterator<char>(file)),{});assert(text.front()=='\n' && text.back()=='\n');
  const std::string line=text.substr(1,text.size()-2);CanIrqDebugRecord parsed;
  assert(parse_can_irq_debug(line,parsed));const auto original=parsed.record;
  assert(original.irq==66 && original.index==5 && original.timer_us==707978 && original.esr==0xff000013);
  if(test==0) {
    for(size_t cut=0;cut<=text.size();cut++) {
      CanIrqDiagnostics diag;PandaDebugLog logs;std::vector<std::string> messages;unsigned captures=0,reads=0;
      diag.observe_health(30,8,true);logs.observe_uptime(30);diag.observe_onroad(true);
      auto report=[&](const std::string &s){messages.push_back(s);};
      auto accept=[&](const can_irq_snapshot_t &r,uint64_t now){captures++;return diag.observe_debug_record(r,now,report);};
      logs.append(text.substr(0,cut),100,[](unsigned){assert(false);},accept);
      logs.append(text.substr(cut),101,[](unsigned){assert(false);},accept);
      assert(captures==1 && messages.size()==1);
      assert(messages[0].find("source=mcu_b6_retained")!=std::string::npos);
      assert(messages[0].find("mcu_timer_us=707978")!=std::string::npos);
      diag.poll(200,true,[&](uint16_t,uint8_t*,uint16_t){reads++;return 0;},report);assert(reads==0);
      for(int i=0;i<40;i++)logs.poll(1000000000ULL+i*100000000ULL,true,true,report);
      assert(messages.size()==5);  // direct + canonical cache receipt, two text-cache passes, summary
    }
  } else if(test==1) {
    CanIrqDiagnostics diag;PandaDebugLog logs;std::vector<std::string> messages;
    auto report=[&](const std::string&s){messages.push_back(s);};
    auto accept=[&](const can_irq_snapshot_t&r,uint64_t now){return diag.observe_debug_record(r,now,report);};
    logs.observe_uptime(30);diag.observe_health(30,8,true);
    logs.append(text,1,[](unsigned){},accept);
    logs.append(replace(text,"pass=0x00000001","pass=0x00000002"),2,[](unsigned){},accept);
    logs.append(replace(text,"timer_us=0x000acd8a","timer_us=0x000acd8b"),3,[](unsigned){},accept);
    logs.finish(4,report);assert(messages.size()==2);
    assert(messages.back().find("duplicate_records=1 conflicting_records=1")!=std::string::npos);
    diag.observe_onroad(true);diag.poll(5,false,[](uint16_t,uint8_t*,uint16_t){assert(false);return 0;},report);
    assert(messages.back().find("mcu_timer_us=707978")!=std::string::npos && messages.back().find("source=mcu_b6_cache")!=std::string::npos);
  } else if(test==2) {
    std::vector<std::string> bad={line+" extra",line.substr(0,line.size()-1),
      replace(line,"slot=0x00000005","slot=0x00000009"),replace(line,"pass=0x00000001","pass=0x00000003"),
      replace(line,"irq=0x00000042","irq=0x00000041"),replace(line,"flags=0x00000001","flags=0x00000009"),
      replace(line,"can_number=0x00000001","can_number=0x00000002"),replace(line,"limit=0x00002ee0","limit=0x00000000"),
      replace(line,"count=0x00002ee1","count=0x00002ee0"),replace(line,"slot=0x00000005","slot=5"),
      replace(line,"nvic_pending=0x00000000","nvic_pending=0x00000002"),replace(line,"fault=0x00000008","fault=0x00000004")};
    PandaDebugLog logs;unsigned capture=0;std::vector<std::string> messages;
    for(const auto&s:bad) {
      assert(!parse_can_irq_debug(s,parsed));
      logs.append(s+"\n",1,[](unsigned){assert(false);},[&](const can_irq_snapshot_t&,uint64_t){capture++;return CanIrqDiagnostics::DebugRecordResult::ADDED;});
    }
    assert(capture==0);logs.finish(2,[&](const std::string&s){messages.push_back(s);});
    assert(messages.size()==1 && messages[0].find("invalid_records=12")!=std::string::npos);
  } else if(test==3) {
    CanIrqDiagnostics diag;PandaDebugLog logs;std::vector<std::string> messages;
    auto report=[&](const std::string&s){messages.push_back(s);};
    auto accept=[&](const can_irq_snapshot_t&r,uint64_t now){return diag.observe_debug_record(r,now,report);};
    diag.observe_health(40,8,true);logs.observe_uptime(40);logs.append(text,100,[](unsigned){},accept);
    logs.append(text.substr(0,100),101,[](unsigned){},accept);
    diag.observe_health(1,8,true);logs.observe_uptime(1);
    logs.append(text.substr(100),102,[](unsigned){},accept);assert(messages.size()==1);
    logs.append(text,103,[](unsigned){},accept);assert(messages.size()==2);
  } else if(test==4) {
    // A dropped first log delivery never blocks capture. The existing cache
    // can replay later; no fabricated disk/transport acknowledgement exists.
    CanIrqDiagnostics diag;PandaDebugLog logs;unsigned attempts=0;std::vector<std::string> persisted;
    auto accept=[&](const can_irq_snapshot_t&r,uint64_t now){return diag.observe_debug_record(r,now,[&](const std::string&){attempts++;});};
    logs.append(text,1,[](unsigned){},accept);assert(attempts==1);
    for(int i=0;i<40;i++)logs.poll(1000000000ULL+i*100000000ULL,true,true,[&](const std::string&s){persisted.push_back(s);});
    assert(persisted.size()==3 && persisted[0].find(CAN_IRQ_DEBUG_PREFIX)!=std::string::npos);
    assert(persisted.back().find("delivery=best_effort")!=std::string::npos);
  } else if(test==5) {
    PandaDebugLog logs;unsigned captures=0;std::vector<std::string> messages;
    logs.append(text.substr(0,100),1,[](unsigned){},[&](const can_irq_snapshot_t&,uint64_t){captures++;return CanIrqDiagnostics::DebugRecordResult::ADDED;});
    logs.finish(2,[&](const std::string&s){messages.push_back(s);});assert(captures==0);
    assert(messages.size()==2 && messages[0].find("complete=0")!=std::string::npos);
  } else if(test==7) {
    CanIrqDiagnostics diag;PandaDebugLog logs;std::vector<std::string> messages;unsigned reads=0;
    auto report=[&](const std::string&s){messages.push_back(s);};
    diag.observe_health(30,8,false);
    diag.poll(1000000000ULL,true,[&](uint16_t,uint8_t*,uint16_t){reads++;return -7;},report);
    assert(reads==1 && messages.size()==1);
    diag.observe_onroad(true);
    logs.append(text,2000000000ULL,[](unsigned){},[&](const can_irq_snapshot_t&r,uint64_t now){return diag.observe_debug_record(r,now,report);});
    assert(messages.size()==2 && messages.back().find("mcu_b6_retained")!=std::string::npos);
    diag.poll(3000000000ULL,false,[&](uint16_t,uint8_t*,uint16_t){reads++;return -7;},report);
    assert(reads==1);
  } else if(test==8) {
    CanIrqDiagnostics diag;PandaDebugLog logs;std::vector<std::string> messages;
    auto report=[&](const std::string&s){messages.push_back(s);};
    for(unsigned i=0;i<40;i++)logs.append("Temporary fault occurred: "+std::to_string(i)+"\n",1,[](unsigned){});
    logs.append(text,2,[](unsigned){},[&](const can_irq_snapshot_t&r,uint64_t now){return diag.observe_debug_record(r,now,report);});
    assert(messages.size()==1); // The canonical binary record survives the text-cache drop.
    logs.finish(3,report);assert(messages.back().find("queue_dropped=9")!=std::string::npos);
    diag.observe_onroad(true);diag.poll(4,false,[](uint16_t,uint8_t*,uint16_t){assert(false);return 0;},report);
    assert(messages.back().find("mcu_b6_cache")!=std::string::npos);
  } else if(test==6) {
    auto start=std::chrono::steady_clock::now();unsigned accepted=0;
    for(int i=0;i<100000;i++)accepted+=parse_can_irq_debug(line,parsed);
    auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();
    assert(accepted==100000);std::cout<<"parse_wall_ns="<<ns<<" samples="<<accepted<<" bytes="<<text.size()<<"\n";
  } else assert(false);
}
