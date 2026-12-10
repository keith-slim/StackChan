#include "../main/hal/board/rtp_jpeg_packetizer.h"
#include <cassert>
#include <cstdio>
#include <vector>
#include <string>
#include <iterator>

using namespace stackchan::rtp_jpeg;
int main() {
    // Synthetic baseline header with the four standard Huffman tables.
    // This fixture checks packetization, not image decode (server tests use Pillow).
    const std::string hex=
        "ffd8ffdb00840001010101010101010101010101010101010101010101010101010101010101010101010101010101010101"
        "0101010101010101010101010101010101010101010102020202020202020202020202020202020202020202020202020202"
        "020202020202020202020202020202020202020202020202020202020202020202020202ffc0001108001000100301220002"
        "1101031101ffc401a20000010501010101010100000000000000000102030405060708090a0b100002010303020403050504"
        "040000017d01020300041105122131410613516107227114328191a1082342b1c11552d1f02433627282090a161718191a25"
        "262728292a3435363738393a434445464748494a535455565758595a636465666768696a737475767778797a838485868788"
        "898a92939495969798999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae1e2e3"
        "e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9fa0100030101010101010101010000000000000102030405060708090a0b11000201"
        "02040403040705040400010277000102031104052131061241510761711322328108144291a1b1c109233352f0156272d10a"
        "162434e125f11718191a262728292a35363738393a434445464748494a535455565758595a636465666768696a7374757677"
        "78797a82838485868788898a92939495969798999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3"
        "d4d5d6d7d8d9dae2e3e4e5e6e7e8e9eaf2f3f4f5f6f7f8f9faffda000c03010002110311003f005555555555555555555555"
        "555555555555555555ffd9";
    std::vector<uint8_t> jpeg;
    for(size_t i=0;i<hex.size();i+=2) jpeg.push_back(std::stoi(hex.substr(i,2),nullptr,16));
    Frame frame;
    assert(Parse(jpeg.data(),jpeg.size(),16,16,frame));
    assert(frame.type==1 && frame.size==20);
    assert(!Parse(jpeg.data(),jpeg.size(),32,16,frame));
    assert(!Parse(jpeg.data(),jpeg.size()-1,16,16,frame));
    assert(Parse(jpeg.data(),jpeg.size(),16,16,frame));
    const char* meta="test";
    uint32_t seq=65535;
    unsigned calls=0;
    assert(Packetize(frame,meta,123,9000,seq,[&](const uint8_t* p,size_t n) {
        ++calls;
        assert(n<=1440 && p[0]==0x90 && p[1]==(26|128));
        assert(Get16(p+2)==65535 && Get16(p+12)==0x5343);
        assert(p[24]==1 && p[25]==255 && p[26]==2 && p[27]==2);
        assert(Get16(p+30)==128 && n==160+frame.size);
        assert(std::memcmp(p+32,frame.tables.data(),128)==0);
        return true;
    }));
    assert(calls==1 && seq==65536);
    std::vector<uint8_t> scan(5000,0x55);
    frame.scan=scan.data();frame.size=scan.size();
    size_t received=0;calls=0;
    assert(Packetize(frame,meta,123,9001,seq,[&](const uint8_t* p,size_t n) {
        ++calls;assert(n<=1440);
        size_t offset=(size_t(p[21])<<16)|(size_t(p[22])<<8)|p[23];
        assert(offset==received);
        size_t h=28+(offset==0?132:0);
        assert(n>h);
        received+=n-h;
        assert(bool(p[1]&128)==(received==scan.size()));
        return true;
    }));
    assert(received==scan.size() && calls>1);
    calls=0;
    assert(!Packetize(frame,meta,123,9002,seq,[&](const uint8_t*,size_t){++calls;return false;}));
    assert(calls==1);
    // The synthetic fixture uses 4:2:0. Change the SOF luma sampling
    // byte to 2x1 and verify the existing RFC2435 type-0 path.
    const uint8_t sof_marker[]={0xff,0xc0,0x00,0x11};
    auto sof=std::search(jpeg.begin(),jpeg.end(),std::begin(sof_marker),std::end(sof_marker));
    assert(sof!=jpeg.end() && jpeg.end()-sof>=12 && sof[11]==0x22);
    sof[11]=0x21;
    assert(Parse(jpeg.data(),jpeg.size(),16,16,frame));
    assert(frame.type==0 && frame.size==20);
    calls=0;
    assert(Packetize(frame,meta,123,9003,seq,[&](const uint8_t* p,size_t n) {
        ++calls;
        assert(p[24]==0 && p[25]==255 && n==160+frame.size);
        assert(std::memcmp(p+32,frame.tables.data(),128)==0);
        return true;
    }));
    assert(calls==1);
    std::puts("RTP/JPEG packetizer tests passed");
}
