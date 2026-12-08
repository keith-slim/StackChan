#include "stackchan/port_stage1/speech_text_log.h"
#include <cassert>
#include <string>
#include <vector>
using stackchan::stage1::event_log::ForEachSpeechText;
int main() {
    std::vector<std::string> lines;
    auto record=[&](const char* text){lines.emplace_back(text);};
    ForEachSpeechText<193>(0,"conversation","ignored",record);
    ForEachSpeechText<193>(1,"conversation","",record);
    assert(lines.empty());
    std::string body="session=abc managed_id=999\n";
    for(int i=0;i<150;++i)body+="夢";
    body+="終わり";
    ForEachSpeechText<193>(123,"conversation",body.c_str(),record);
    assert(lines.size()>1);
    const std::string prefix="[SPEECH] kind=conversation phase=subtitle managed_id=123 text=";
    std::string joined;
    for(const auto& line:lines){
        assert(line.size()<=192&&line.find(prefix)==0);
        auto part=line.substr(prefix.size());
        assert(!part.empty()&&(static_cast<unsigned char>(part[0])&0xc0)!=0x80);
        joined+=part;
    }
    body[body.find('\n')]=' ';
    assert(joined==body);
    lines.clear();
    ForEachSpeechText<193>(1,"sleep_talk","夢\r\n\x1b[EVENT]",record);
    assert(lines.size()==1&&lines[0].find("夢   [EVENT]")!=std::string::npos);
}
