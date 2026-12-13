// cavity-packer : finite-candidate 3D packing prototype with contact constraints.
// C++20, no external libraries.  Units are millimetres unless noted.
#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <queue>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <variant>
#include <vector>
#include <new>
#include <cstddef>
#ifdef PACKER_ENABLE_GPU_VALIDATION
#include "gpu_candidate_validation.hpp"
#endif
#if defined(__linux__)
#include <unistd.h>
#include <malloc.h>
#endif

using namespace std;
namespace fs = std::filesystem;

#ifdef PACKER_MEMPROFILE
struct MemProfileSite {
    atomic<uintptr_t> caller{0};
    atomic<int64_t> live_bytes{0};
};
static constexpr size_t MEMPROFILE_SITES=65536;
static MemProfileSite g_memprofile_sites[MEMPROFILE_SITES];
static atomic<int64_t> g_memprofile_live_bytes{0};
static atomic<int64_t> g_memprofile_allocations{0};

struct alignas(max_align_t) MemProfileHeader {
    size_t size=0;
    MemProfileSite* site=nullptr;
};
static_assert(sizeof(MemProfileHeader)%alignof(max_align_t)==0, "profile header alignment");

static MemProfileSite* memprofile_site_for(uintptr_t caller) {
    uint64_t h=caller;
    h^=h>>33; h*=0xff51afd7ed558ccdULL; h^=h>>33;
    for (size_t probe=0;probe<256;++probe) {
        auto& site=g_memprofile_sites[(h+probe)&(MEMPROFILE_SITES-1)];
        uintptr_t expected=0;
        if (site.caller.compare_exchange_strong(expected,caller,memory_order_relaxed) ||
            expected==caller)
            return &site;
    }
    return &g_memprofile_sites[0];
}
void* operator new(size_t size) {
    if (size==0) size=1;
    void* raw=malloc(sizeof(MemProfileHeader)+size);
    if (!raw) throw bad_alloc();
    auto* header=static_cast<MemProfileHeader*>(raw);
    header->size=size;
    header->site=memprofile_site_for(
        reinterpret_cast<uintptr_t>(__builtin_return_address(0)));
    header->site->live_bytes.fetch_add(static_cast<int64_t>(size),memory_order_relaxed);
    g_memprofile_live_bytes.fetch_add(static_cast<int64_t>(size),memory_order_relaxed);
    g_memprofile_allocations.fetch_add(1,memory_order_relaxed);
    return header+1;
}
void* operator new[](size_t size) { return operator new(size); }
void operator delete(void* ptr) noexcept {
    if (!ptr) return;
    auto* header=static_cast<MemProfileHeader*>(ptr)-1;
    header->site->live_bytes.fetch_sub(static_cast<int64_t>(header->size),memory_order_relaxed);
    g_memprofile_live_bytes.fetch_sub(static_cast<int64_t>(header->size),memory_order_relaxed);
    free(header);
}
void operator delete[](void* ptr) noexcept { operator delete(ptr); }
void operator delete(void* ptr,size_t) noexcept { operator delete(ptr); }
void operator delete[](void* ptr,size_t) noexcept { operator delete(ptr); }
struct MemProfileDumper {
    ~MemProfileDumper() {
        struct Row { int64_t live; uintptr_t caller; };
        vector<Row> rows;
        rows.reserve(24);
        for (const auto& site : g_memprofile_sites) {
            const int64_t live=site.live_bytes.load(memory_order_relaxed);
            if (live<=0) continue;
            rows.push_back({live,site.caller.load(memory_order_relaxed)});
        }
        sort(rows.begin(),rows.end(),[](const Row& a,const Row& b){return a.live>b.live;});
        fprintf(stderr,"MEMPROFILE live_bytes=%lld allocations=%lld sites=%zu\n",
            (long long)g_memprofile_live_bytes.load(memory_order_relaxed),
            (long long)g_memprofile_allocations.load(memory_order_relaxed),rows.size());
        for (size_t i=0;i<min<size_t>(rows.size(),24);++i)
            fprintf(stderr,"MEMPROFILE site[%zu] live=%lld addr=0x%llx\n",i,
                (long long)rows[i].live,(unsigned long long)rows[i].caller);
    }
};
static MemProfileDumper g_memprofile_dumper;
#endif


// Best-effort current process RSS for the Linux/WSL production build. Other
// platforms return 0 and simply do not enforce the optional graph memory guard.
static void log_malloc_stats(const string& tag) {
#if defined(__linux__)
    const struct mallinfo2 info=mallinfo2();
    cerr<<"MALLOC_STATS tag="<<tag
        <<" arena="<<info.arena
        <<" ordblks="<<info.ordblks
        <<" hblkhd="<<info.hblkhd
        <<" uordblks="<<info.uordblks
        <<" fordblks="<<info.fordblks
        <<" keepcost="<<info.keepcost<<endl;
#else
    (void)tag;
#endif
}
static void trim_process_heap() {
#if defined(__linux__)
    malloc_trim(0);
#endif
}

static size_t process_resident_kb() {
#if defined(__linux__)
    ifstream statm("/proc/self/statm");
    size_t total_pages=0,resident_pages=0;
    if (statm >> total_pages >> resident_pages) {
        const long page_size=sysconf(_SC_PAGESIZE);
        if (page_size>0)
            return resident_pages*static_cast<size_t>(page_size)/1024;
    }
#endif
    return 0;
}

// ---------------------------------------------------------------------------
// Minimal JSON DOM.  It is deliberately small and dependency-free.
// ---------------------------------------------------------------------------
struct Json {
    using Array = vector<Json>;
    using Object = map<string, Json>;
    variant<nullptr_t, bool, double, string, Array, Object> v;
    Json() : v(nullptr) {}
    Json(nullptr_t) : v(nullptr) {}
    Json(bool b) : v(b) {}
    Json(int i) : v(static_cast<double>(i)) {}
    Json(int64_t i) : v(static_cast<double>(i)) {}
    Json(size_t i) : v(static_cast<double>(i)) {}
    Json(double d) : v(d) {}
    Json(const char* s) : v(string(s)) {}
    Json(string s) : v(move(s)) {}
    Json(Array a) : v(move(a)) {}
    Json(Object o) : v(move(o)) {}
    bool is_null() const { return holds_alternative<nullptr_t>(v); }
    bool is_bool() const { return holds_alternative<bool>(v); }
    bool is_num() const { return holds_alternative<double>(v); }
    bool is_str() const { return holds_alternative<string>(v); }
    bool is_arr() const { return holds_alternative<Array>(v); }
    bool is_obj() const { return holds_alternative<Object>(v); }
    bool b(bool def=false) const { auto p=get_if<bool>(&v); return p?*p:def; }
    double n(double def=0) const { auto p=get_if<double>(&v); return p?*p:def; }
    const string& s() const { static string e; auto p=get_if<string>(&v); return p?*p:e; }
    const string& s(const string& def) const { auto p=get_if<string>(&v); return p?*p:def; }
    const Array& a() const { static Array e; auto p=get_if<Array>(&v); return p?*p:e; }
    Array& a() { static Array e; auto p=get_if<Array>(&v); return p?*p:e; }
    const Object& o() const { static Object e; auto p=get_if<Object>(&v); return p?*p:e; }
    Object& o() { static Object e; auto p=get_if<Object>(&v); return p?*p:e; }
    bool has(const string& k) const { return is_obj() && o().count(k); }
    const Json& at(const string& k) const {
        static Json nul;
        if (!is_obj()) return nul;
        auto it=o().find(k); return it==o().end()?nul:it->second;
    }
    Json& operator[](const string& k) {
        if (!is_obj()) v=Object{};
        return get<Object>(v)[k];
    }
    const Json& operator[](size_t i) const {
        static Json nul; if(!is_arr()||i>=a().size()) return nul; return a()[i];
    }
    void push_back(Json x) { if(!is_arr()) v=Array{}; get<Array>(v).push_back(move(x)); }
};

static string json_escape(const string& s) {
    ostringstream o;
    o << '"';
    for (unsigned char c : s) {
        switch(c) {
            case '"': o << "\\\""; break;
            case '\\': o << "\\\\"; break;
            case '\b': o << "\\b"; break;
            case '\f': o << "\\f"; break;
            case '\n': o << "\\n"; break;
            case '\r': o << "\\r"; break;
            case '\t': o << "\\t"; break;
            default:
                if (c < 0x20) {
                    o << "\\u" << hex << setw(4) << setfill('0') << (int)c << dec << setfill(' ');
                } else o << c;
        }
    }
    o << '"';
    return o.str();
}

static void json_dump_rec(ostringstream& o, const Json& j, int indent, int level, int precision) {
    auto pad=[&](int l){ if(indent>0){ o << string((size_t)l*indent,' '); } };
    if (j.is_null()) { o << "null"; return; }
    if (j.is_bool()) { o << (j.b()?"true":"false"); return; }
    if (j.is_num()) {
        double d=j.n();
        if (std::isfinite(d)) {
            if (d==0) d=0; // no -0
            o << setprecision(precision) << d;
        } else o << "null";
        return;
    }
    if (j.is_str()) { o << json_escape(j.s()); return; }
    if (j.is_arr()) {
        o << "[";
        if(!j.a().empty()) { if(indent>0) o << '\n'; }
        for(size_t i=0;i<j.a().size();++i) {
            if(indent>0){ pad(level+1); }
            json_dump_rec(o,j.a()[i],indent,level+1,precision);
            if(i+1<j.a().size()) o << ',';
            if(indent>0) o << '\n';
        }
        if(indent>0 && !j.a().empty()) pad(level);
        o << "]"; return;
    }
    o << "{";
    if(!j.o().empty()) { if(indent>0) o << '\n'; }
    size_t i=0;
    for(auto& [k,v]:j.o()) {
        if(indent>0) pad(level+1);
        o << json_escape(k) << (indent>0?": ":":");
        json_dump_rec(o,v,indent,level+1,precision);
        if(++i<j.o().size()) o << ',';
        if(indent>0) o << '\n';
    }
    if(indent>0 && !j.o().empty()) pad(level);
    o << "}";
}
static string json_dump(const Json& j, int indent=2, int precision=15) {
    ostringstream o; json_dump_rec(o,j,indent,0,precision); return o.str();
}

struct JsonParser {
    const string& s; size_t p=0;
    explicit JsonParser(const string& t):s(t){}
    void ws(){ while(p<s.size() && isspace((unsigned char)s[p])) ++p; }
    [[noreturn]] void err(const string& m){ throw runtime_error("JSON parse error at byte "+to_string(p)+": "+m); }
    Json parse(){ ws(); Json j=value(); ws(); if(p!=s.size()) err("trailing data"); return j; }
    Json value(){
        ws(); if(p>=s.size()) err("unexpected end");
        char c=s[p];
        if(c=='{') return object();
        if(c=='[') return array();
        if(c=='"') return Json(parse_string());
        if(c=='t'){ if(s.substr(p,4)=="true"){p+=4;return Json(true);} err("bad true"); }
        if(c=='f'){ if(s.substr(p,5)=="false"){p+=5;return Json(false);} err("bad false"); }
        if(c=='n'){ if(s.substr(p,4)=="null"){p+=4;return Json(nullptr);} err("bad null"); }
        if(c=='-'||isdigit((unsigned char)c)) return number();
        err("unexpected character");
    }
    Json object(){
        ++p; Json j(Json::Object{}); ws();
        if(p<s.size()&&s[p]=='}'){++p;return j;} 
        while(true){
            ws(); if(p>=s.size()||s[p]!='"') err("expected object key");
            string k=parse_string(); ws(); if(p>=s.size()||s[p]!=':') err("expected ':'"); ++p;
            j[k]=value(); ws();
            if(p<s.size()&&s[p]==','){++p;continue;}
            if(p<s.size()&&s[p]=='}'){++p;break;}
            err("expected ',' or '}'");
        }
        return j;
    }
    Json array(){
        ++p; Json j(Json::Array{}); ws();
        if(p<s.size()&&s[p]==']'){++p;return j;}
        while(true){
            j.push_back(value()); ws();
            if(p<s.size()&&s[p]==','){++p;continue;}
            if(p<s.size()&&s[p]==']'){++p;break;}
            err("expected ',' or ']'");
        }
        return j;
    }
    static void append_utf8(string& out, uint32_t cp){
        if(cp<=0x7f) out.push_back((char)cp);
        else if(cp<=0x7ff){ out.push_back((char)(0xc0|(cp>>6))); out.push_back((char)(0x80|(cp&0x3f))); }
        else if(cp<=0xffff){ out.push_back((char)(0xe0|(cp>>12))); out.push_back((char)(0x80|((cp>>6)&0x3f))); out.push_back((char)(0x80|(cp&0x3f))); }
        else { out.push_back((char)(0xf0|(cp>>18))); out.push_back((char)(0x80|((cp>>12)&0x3f))); out.push_back((char)(0x80|((cp>>6)&0x3f))); out.push_back((char)(0x80|(cp&0x3f))); }
    }
    string parse_string(){
        if(s[p]!='"') err("expected string"); ++p; string out;
        while(p<s.size()){
            unsigned char c=s[p++];
            if(c=='"') return out;
            if(c=='\\'){
                if(p>=s.size()) err("bad escape"); char e=s[p++];
                switch(e){
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        if(p+4>s.size()) err("bad \\u");
                        auto hexv=[&](char h)->int{ if(h>='0'&&h<='9')return h-'0'; if(h>='a'&&h<='f')return h-'a'+10; if(h>='A'&&h<='F')return h-'A'+10; err("bad hex"); };
                        uint32_t cp=(uint32_t)(hexv(s[p])*4096+hexv(s[p+1])*256+hexv(s[p+2])*16+hexv(s[p+3])); p+=4;
                        if(cp>=0xd800&&cp<=0xdbff && p+6<=s.size() && s[p]=='\\' && s[p+1]=='u'){
                            p+=2; uint32_t lo=(uint32_t)(hexv(s[p])*4096+hexv(s[p+1])*256+hexv(s[p+2])*16+hexv(s[p+3])); p+=4;
                            cp=0x10000+((cp-0xd800)<<10)+(lo-0xdc00);
                        }
                        append_utf8(out,cp); break;
                    }
                    default: err("unknown escape");
                }
            } else out.push_back((char)c);
        }
        err("unterminated string");
    }
    Json number(){
        size_t st=p;
        if(s[p]=='-') ++p;
        while(p<s.size()&&isdigit((unsigned char)s[p])) ++p;
        if(p<s.size()&&s[p]=='.'){++p; while(p<s.size()&&isdigit((unsigned char)s[p])) ++p;}
        if(p<s.size()&&(s[p]=='e'||s[p]=='E')){++p; if(p<s.size()&&(s[p]=='+'||s[p]=='-'))++p; while(p<s.size()&&isdigit((unsigned char)s[p]))++p;}
        char* end=nullptr; string t=s.substr(st,p-st); double d=strtod(t.c_str(),&end);
        if(end!=t.c_str()+t.size()) err("bad number");
        return Json(d);
    }
};
static Json parse_json_file(const string& fn){
    ifstream f(fn, ios::binary); if(!f) throw runtime_error("cannot open input file: "+fn);
    string txt((istreambuf_iterator<char>(f)),{});
    return JsonParser(txt).parse();
}
template<class Write>
static void write_file_atomic(const string& fn, Write write){
    const auto parent=fs::path(fn).parent_path();
    if(!parent.empty()) fs::create_directories(parent);
    string tmp=fn+".tmp."+to_string((long long)chrono::steady_clock::now().time_since_epoch().count());
    try {
        ofstream f(tmp,ios::binary);
        if(!f) throw runtime_error("cannot write "+tmp);
        write(f);
        f.close();
        if(!f) throw runtime_error("write failed "+tmp);
        fs::rename(tmp,fn);
    } catch (...) {
        error_code ignored;
        fs::remove(tmp,ignored);
        throw;
    }
}
static void write_text_atomic(const string& fn, const string& data){
    write_file_atomic(fn,[&](ostream& out){out<<data;});
}
static string base64_encode(const string& in){
    static const char* T="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    string out; size_t i=0;
    while(i<in.size()){
        uint32_t a=(unsigned char)in[i++]; uint32_t b=i<in.size()?(unsigned char)in[i++]:0; uint32_t c=i<in.size()?(unsigned char)in[i++]:0;
        uint32_t t=(a<<16)|(b<<8)|c;
        out.push_back(T[(t>>18)&63]); out.push_back(T[(t>>12)&63]);
        out.push_back(i-1<in.size()?T[(t>>6)&63]:'='); // corrected below by canonical length logic
        out.push_back(i<in.size()?T[t&63]:'=');
    }
    // The expression above is subtly hard to read; rebuild deterministically.
    out.clear(); i=0;
    while(i+2<in.size()){
        uint32_t a=(unsigned char)in[i], b=(unsigned char)in[i+1], c=(unsigned char)in[i+2]; i+=3;
        uint32_t t=(a<<16)|(b<<8)|c;
        out.push_back(T[(t>>18)&63]); out.push_back(T[(t>>12)&63]); out.push_back(T[(t>>6)&63]); out.push_back(T[t&63]);
    }
    if(i<in.size()){
        uint32_t a=(unsigned char)in[i]; uint32_t b=i+1<in.size()?(unsigned char)in[i+1]:0; uint32_t t=(a<<16)|(b<<8);
        out.push_back(T[(t>>18)&63]); out.push_back(T[(t>>12)&63]);
        out.push_back(i+1<in.size()?T[(t>>6)&63]:'='); out.push_back('=');
    }
    return out;
}
static string base64_decode(const string& in){
    auto val=[](char c)->int{
        if(c>='A'&&c<='Z')return c-'A'; if(c>='a'&&c<='z')return c-'a'+26;
        if(c>='0'&&c<='9')return c-'0'+52; if(c=='+')return 62; if(c=='/')return 63; return -1;
    };
    string out; uint32_t buf=0; int bits=0;
    for(char c:in){ if(c=='=') break; int x=val(c); if(x<0) continue; buf=(buf<<6)|(uint32_t)x; bits+=6; if(bits>=8){ bits-=8; out.push_back((char)((buf>>bits)&0xff)); } }
    return out;
}

// ---------------------------------------------------------------------------
// Geometry and input model
// ---------------------------------------------------------------------------
static constexpr double GEOM_EPS = 1e-9;
static constexpr double PI = 3.141592653589793238462643383279502884;
static constexpr const char* CANDIDATE_POLICY_VERSION = "candidate-policy-v5-authoritative-curve-line-arc-20261213";
static constexpr int64_t UM_PER_MM = 1000000; // Integer coordinate encoding uses 1e-6 mm units.

struct Vec2 {
    double x=0,y=0;
    Vec2()=default; Vec2(double a,double b):x(a),y(b){}
    Vec2 operator+(const Vec2&o)const{return {x+o.x,y+o.y};}
    Vec2 operator-(const Vec2&o)const{return {x-o.x,y-o.y};}
    Vec2 operator*(double s)const{return {x*s,y*s};}
    Vec2 operator/(double s)const{return {x/s,y/s};}
};
static double dot2(const Vec2&a,const Vec2&b){return a.x*b.x+a.y*b.y;}
static double cross2(const Vec2&a,const Vec2&b){return a.x*b.y-a.y*b.x;}
static double len2(const Vec2&a){return sqrt(dot2(a,a));}
static double dist2(const Vec2&a,const Vec2&b){return len2(a-b);}
static Vec2 perp_left(const Vec2&a){return {-a.y,a.x};}
static Vec2 perp_right(const Vec2&a){return {a.y,-a.x};}

#include "curve_geometry.hpp"

static double g_curve_mesh_tolerance_mm = 0.05;

struct Vec3 {
    double x=0,y=0,z=0;
    Vec3()=default; Vec3(double a,double b,double c):x(a),y(b),z(c){}
    Vec3 operator+(const Vec3&o)const{return {x+o.x,y+o.y,z+o.z};}
    Vec3 operator-(const Vec3&o)const{return {x-o.x,y-o.y,z-o.z};}
    Vec3 operator*(double s)const{return {x*s,y*s,z*s};}
};
static double dot3(const Vec3&a,const Vec3&b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static double len3(const Vec3&a){return sqrt(dot3(a,a));}
static double dist3(const Vec3&a,const Vec3&b){return len3(a-b);}

// Opposite headings have the same rectangular footprint.
static constexpr array<pair<double,double>,2> box_planar_headings{{{1.,0.},{0.,1.}}};

struct Poly {
    vector<Vec2> outer;
    vector<vector<Vec2>> holes;
    // Authoritative line/arc boundary.  outer/holes are a derived, error-bounded
    // point cache used by broad-phase and legacy acceleration code only.
    shared_ptr<const curve_geom::Profile> curve;
    // Lazily built line-only profile for legacy Poly literals that predate the
    // curve field. Stored on the object to avoid temporaries aliasing each
    // other in expressions with multiple effective_curve() arguments.
    mutable shared_ptr<const curve_geom::Profile> fallback_curve;
    bool empty() const { return outer.size()<3; }
};

static curve_geom::Profile line_profile_from_poly(const Poly& p) {
    return curve_geom::profile_from_point_rings(p.outer, p.holes);
}

static inline const curve_geom::Profile& effective_curve(const Poly& p) {
    if (p.curve) return *p.curve;
    if (!p.fallback_curve)
        p.fallback_curve=make_shared<const curve_geom::Profile>(line_profile_from_poly(p));
    return *p.fallback_curve;
}

static void canonicalize_derived_ring(vector<Vec2>& ring, bool want_ccw) {
    if (ring.size()<3) return;
    double area2=0.0;
    for(size_t i=0;i<ring.size();++i){
        const auto& a=ring[i]; const auto& b=ring[(i+1)%ring.size()];
        area2+=a.x*b.y-b.x*a.y;
    }
    if ((area2>0.0)!=want_ccw) reverse(ring.begin(),ring.end());
    size_t best=0;
    for(size_t i=1;i<ring.size();++i)
        if(ring[i].x<ring[best].x-1e-10 ||
           (fabs(ring[i].x-ring[best].x)<=1e-10 && ring[i].y<ring[best].y)) best=i;
    rotate(ring.begin(),ring.begin()+best,ring.end());
}

static Poly make_poly_from_curve(const curve_geom::Profile& profile,
                                 double tolerance = -1.0) {
    if (tolerance < 0.0) tolerance = g_curve_mesh_tolerance_mm;
    Poly p;
    p.curve = make_shared<const curve_geom::Profile>(profile);
    p.outer = profile.outer.tessellate(tolerance);
    canonicalize_derived_ring(p.outer,true);
    for (const auto& hole : profile.holes) {
        auto ring=hole.tessellate(tolerance);
        canonicalize_derived_ring(ring,false);
        p.holes.push_back(move(ring));
    }
    sort(p.holes.begin(),p.holes.end(),[](const vector<Vec2>&a,const vector<Vec2>&b){
        if(a.empty()||b.empty())return a.size()>b.size();
        if(fabs(a[0].x-b[0].x)>1e-10)return a[0].x<b[0].x;
        return a[0].y<b[0].y;
    });
    return p;
}

static Poly transform_poly(const Poly& in, Vec2 x_axis, Vec2 y_axis, Vec2 origin) {
    if (in.curve)
        return make_poly_from_curve(
            curve_geom::transform_profile(*in.curve,x_axis,y_axis,origin),
            g_curve_mesh_tolerance_mm);
    Poly out;
    auto turn=[&](Vec2 q) { return origin + x_axis * q.x + y_axis * q.y; };
    out.outer.reserve(in.outer.size());
    for (Vec2 q : in.outer) out.outer.push_back(turn(q));
    for (const auto& h : in.holes) {
        vector<Vec2> hh; hh.reserve(h.size());
        for (Vec2 q : h) hh.push_back(turn(q));
        out.holes.push_back(move(hh));
    }
    return out;
}

static Poly translate_poly(const Poly& in, Vec2 shift) {
    return transform_poly(in,{1,0},{0,1},shift);
}

static Poly rotate_poly(const Poly& in, double c, double s) {
    return transform_poly(in,{c,s},{-s,c},{0,0});
}

static Poly rotate_poly_about(const Poly& in, Vec2 center, double c, double s) {
    const Vec2 origin{center.x-c*center.x+s*center.y,
                      center.y-s*center.x-c*center.y};
    return transform_poly(in,{c,s},{-s,c},origin);
}

// Optional source annotations for polygon extrusions. They are used to build
// the authoritative line/arc CurveProfile, not as hints over a polygon model.
// The point cache in Poly is derived from the profile for acceleration only.
struct ContourFeature {
    enum class Kind { Line, Arc, Circle, Polyline };
    Kind kind=Kind::Polyline;
    vector<Vec2> points;      // polyline path, or source path for diagnostics
    Vec2 p0{},p1{};           // line endpoints
    Vec2 center{};            // arc/circle center, local polygon coordinates
    Vec2 arc_start{},arc_end{};
    double radius=0;
    double start_angle_deg=0,end_angle_deg=0,sweep_deg=0;
    bool ccw=true;
    double length_mm=0;
    double max_error_mm=0;
    // Offline extractor can mark a tiny arc/chamfer as exact-collision-only.
    // Missing field defaults to true for backward compatibility.
    bool candidate_anchor=true;
};
struct ContourFeatureSet {
    bool present=false;
    string source_schema;
    double tolerance_mm=0;
    vector<ContourFeature> outer;
    vector<vector<ContourFeature>> holes;
};

// Convert one fitted feature ring into authoritative line/arc edges. The source
// polygon is still retained as a derived point cache, but the fitted features
// become the boundary representation used by the exact curve predicates.
static bool feature_ring_to_curve(const vector<ContourFeature>& features,
                                  curve_geom::Ring& ring,
                                  double connection_tolerance,
                                  string& why) {
    ring.edges.clear();
    if (features.empty()) { why="empty feature ring"; return false; }
    auto append_edge=[&](curve_geom::Edge e)->bool {
        if (e.is_line() && dist2(e.a,e.b)<=1e-10) return true;
        if (!ring.edges.empty()) {
            const double gap=dist2(ring.edges.back().b,e.a);
            if (gap>connection_tolerance+1e-7) {
                why="non-contiguous fitted features (gap "+to_string(gap)+" mm)";
                return false;
            }
            if (gap>1e-9)
                ring.edges.push_back(curve_geom::Edge::line(ring.edges.back().b,e.a));
        }
        ring.edges.push_back(e);
        return true;
    };
    for (const auto& f : features) {
        if (f.kind==ContourFeature::Kind::Line) {
            if (!append_edge(curve_geom::Edge::line(f.p0,f.p1))) return false;
        } else if (f.kind==ContourFeature::Kind::Polyline) {
            for (size_t i=1;i<f.points.size();++i)
                if (!append_edge(curve_geom::Edge::line(f.points[i-1],f.points[i]))) return false;
        } else if (f.kind==ContourFeature::Kind::Arc || f.kind==ContourFeature::Kind::Circle) {
            double sweep=f.sweep_deg*curve_geom::cg_pi/180.0;
            if (f.kind==ContourFeature::Kind::Circle && fabs(sweep)<2.0*curve_geom::cg_pi-1e-8)
                sweep=(f.ccw?1.0:-1.0)*2.0*curve_geom::cg_pi;
            if (!(f.radius>0)||!isfinite(f.radius)||!isfinite(sweep)||fabs(sweep)<=1e-10) {
                why="degenerate fitted arc";
                return false;
            }
            curve_geom::Edge e=curve_geom::Edge::arc(
                f.center,f.radius,f.start_angle_deg*curve_geom::cg_pi/180.0,sweep);
            if (!append_edge(e)) return false;
        } else {
            why="unsupported feature kind";
            return false;
        }
    }
    if (ring.edges.empty()) { why="no non-degenerate fitted edges"; return false; }
    const double gap=dist2(ring.edges.back().b,ring.edges.front().a);
    if (gap>connection_tolerance+1e-7) {
        why="fitted ring is not closed (gap "+to_string(gap)+" mm)";
        return false;
    }
    if (gap>1e-9)
        ring.edges.push_back(curve_geom::Edge::line(ring.edges.back().b,ring.edges.front().a));
    if (ring.edges.size()<1 || fabs(ring.signed_area())<=1e-8) {
        why="fitted ring has zero area";
        return false;
    }
    return true;
}

static bool profile_from_contour_features(const ContourFeatureSet& features,
                                          curve_geom::Profile& profile,
                                          string& why) {
    if (!features.present) { why="no fitted features"; return false; }
    const double tol=max(1e-5, features.tolerance_mm*1.5+1e-5);
    profile=curve_geom::Profile{};
    profile.fit_tolerance_mm=features.tolerance_mm;
    profile.source_has_arcs=false;
    if (!feature_ring_to_curve(features.outer,profile.outer,tol,why)) return false;
    for (const auto& h : features.holes) {
        curve_geom::Ring ring;
        string hwhy;
        if (!feature_ring_to_curve(h,ring,tol,hwhy)) { why=hwhy; return false; }
        profile.holes.push_back(move(ring));
    }
    for (const auto& e : profile.outer.edges)
        if (e.is_arc()) profile.source_has_arcs=true;
    for (const auto& h : profile.holes)
        for (const auto& e : h.edges) if (e.is_arc()) profile.source_has_arcs=true;
    return true;
}

static ContourFeature feature_from_curve_edge(const curve_geom::Edge& e,
                                              double max_error=0.0) {
    ContourFeature f;
    f.max_error_mm=max_error;
    f.candidate_anchor=true;
    if (e.is_line()) {
        f.kind=ContourFeature::Kind::Line;
        f.p0=e.a; f.p1=e.b;
        f.length_mm=dist2(e.a,e.b);
        f.points={e.a,e.b};
    } else if (e.full_circle()) {
        f.kind=ContourFeature::Kind::Circle;
        f.center=e.center; f.radius=e.radius;
        f.start_angle_deg=0.0;
        f.end_angle_deg=360.0;
        f.sweep_deg=360.0;
        f.ccw=e.sweep>=0;
        f.length_mm=2.0*curve_geom::cg_pi*e.radius;
        f.arc_start=e.a; f.arc_end=e.b;
    } else {
        f.kind=ContourFeature::Kind::Arc;
        f.center=e.center; f.radius=e.radius;
        f.start_angle_deg=e.start_angle*180.0/curve_geom::cg_pi;
        f.sweep_deg=e.sweep*180.0/curve_geom::cg_pi;
        f.end_angle_deg=f.start_angle_deg+f.sweep_deg;
        f.ccw=e.sweep>=0;
        f.arc_start=e.a; f.arc_end=e.b;
        f.length_mm=e.radius*fabs(e.sweep);
    }
    return f;
}

static Json curve_edge_to_json(const curve_geom::Edge& e) {
    if (e.is_line())
        return Json(Json::Object{{"kind","line"},{"p0",Json::Array{e.a.x,e.a.y}},
                     {"p1",Json::Array{e.b.x,e.b.y}}});
    return Json(Json::Object{{"kind","arc"},
        {"center",Json::Array{e.center.x,e.center.y}},
        {"radius_mm",e.radius},
        {"start_angle_deg",e.start_angle*180.0/curve_geom::cg_pi},
        {"sweep_deg",e.sweep*180.0/curve_geom::cg_pi}});
}

static Json curve_ring_to_json(const curve_geom::Ring& ring) {
    Json out(Json::Array{});
    for (const auto& e : ring.edges) out.push_back(curve_edge_to_json(e));
    return out;
}

static Json curve_profile_to_json(const curve_geom::Profile& profile) {
    Json holes(Json::Array{});
    for (const auto& h : profile.holes) holes.push_back(curve_ring_to_json(h));
    return Json(Json::Object{
        {"schema","curve-profile/v1"},
        {"fit_tolerance_mm",profile.fit_tolerance_mm},
        {"max_error_mm",profile.max_error_mm},
        {"outer",curve_ring_to_json(profile.outer)},
        {"holes",move(holes)}});
}

static bool curve_edge_from_json(const Json& j, curve_geom::Edge& edge, string& why) {
    const string kind=j.at("kind").s();
    if (kind=="line") {
        const auto& a=j.at("p0").a(); const auto& b=j.at("p1").a();
        if (a.size()!=2||b.size()!=2) { why="bad line edge"; return false; }
        edge=curve_geom::Edge::line({a[0].n(),a[1].n()},{b[0].n(),b[1].n()});
        return true;
    }
    if (kind=="arc") {
        const auto& c=j.at("center").a();
        if (c.size()!=2) { why="bad arc center"; return false; }
        const double r=j.at("radius_mm").n(-1);
        const double start=j.at("start_angle_deg").n(nan(""));
        const double sweep=j.at("sweep_deg").n(nan(""));
        if (!(r>0)||!isfinite(start)||!isfinite(sweep)||fabs(sweep)<=1e-12) {
            why="bad arc parameters"; return false;
        }
        edge=curve_geom::Edge::arc({c[0].n(),c[1].n()},r,
            start*curve_geom::cg_pi/180.0,sweep*curve_geom::cg_pi/180.0);
        return true;
    }
    why="unknown edge kind '"+kind+"'";
    return false;
}

static bool curve_ring_from_json(const Json& j, curve_geom::Ring& ring, string& why) {
    if (!j.is_arr()) { why="curve ring is not an array"; return false; }
    for (const auto& item : j.a()) {
        curve_geom::Edge e;
        if (!curve_edge_from_json(item,e,why)) return false;
        ring.edges.push_back(e);
    }
    if (ring.edges.empty() || !ring.closed(1e-6)) { why="curve ring is empty or not closed"; return false; }
    return true;
}

static bool curve_profile_from_json(const Json& j, curve_geom::Profile& profile, string& why) {
    if (!j.is_obj()) { why="curve profile is not an object"; return false; }
    profile=curve_geom::Profile{};
    profile.fit_tolerance_mm=j.at("fit_tolerance_mm").n(0);
    profile.max_error_mm=j.at("max_error_mm").n(0);
    if (!curve_ring_from_json(j.at("outer"),profile.outer,why)) return false;
    for (const auto& h : j.at("holes").a()) {
        curve_geom::Ring ring;
        if (!curve_ring_from_json(h,ring,why)) return false;
        profile.holes.push_back(move(ring));
    }
    curve_geom::normalize_profile_winding(profile);
    profile.source_has_arcs=profile.has_arcs();
    return true;
}

static ContourFeatureSet contour_features_from_curve(const curve_geom::Profile& profile) {
    ContourFeatureSet out;
    out.present=true;
    out.source_schema="curve-line-geometry/v1";
    out.tolerance_mm=profile.fit_tolerance_mm;
    for (const auto& e : profile.outer.edges)
        out.outer.push_back(feature_from_curve_edge(e,profile.max_error_mm));
    for (const auto& h : profile.holes) {
        vector<ContourFeature> row;
        for (const auto& e : h.edges)
            row.push_back(feature_from_curve_edge(e,profile.max_error_mm));
        out.holes.push_back(move(row));
    }
    return out;
}
static double signed_area(const vector<Vec2>& p){
    double a=0; for(size_t i=0;i<p.size();++i){const auto&q=p[(i+1)%p.size()]; a+=p[i].x*q.y-q.x*p[i].y;} return a*0.5;
}
static double poly_area_abs(const Poly& p){
    if (p.curve) return p.curve->area();
    double a=fabs(signed_area(p.outer)); for(auto&h:p.holes) a-=fabs(signed_area(h)); return a;
}
static void ensure_winding(vector<Vec2>& p, bool ccw){ if(p.size()<3)return; bool isccw=signed_area(p)>0; if(isccw!=ccw) reverse(p.begin(),p.end()); }
static vector<Vec2> clean_contour(const vector<Vec2>& in){
    vector<Vec2> p; for(auto&q:in){ if(p.empty()||dist2(q,p.back())>1e-8) p.push_back(q); }
    if(p.size()>1 && dist2(p.front(),p.back())<=1e-8) p.pop_back();
    bool changed=true;
    while(changed && p.size()>=3){
        changed=false; vector<Vec2> q;
        for(size_t i=0;i<p.size();++i){
            const Vec2&a=p[(i+p.size()-1)%p.size()], &b=p[i], &c=p[(i+1)%p.size()];
            Vec2 ab=b-a, bc=c-b;
            if(fabs(cross2(ab,bc))<=1e-9 && dot2(ab,bc)>=0){ changed=true; continue; }
            q.push_back(b);
        }
        if(q.size()<3) break; p.swap(q);
    }
    return p;
}
static void normalize_poly(Poly& p){
    p.outer=clean_contour(p.outer);
    for(auto&h:p.holes) h=clean_contour(h);
    p.holes.erase(remove_if(p.holes.begin(),p.holes.end(),[](const vector<Vec2>&h){return h.size()<3;}),p.holes.end());
    double minx=1e300,miny=1e300,maxx=-1e300,maxy=-1e300;
    for(auto&q:p.outer){minx=min(minx,q.x);miny=min(miny,q.y);maxx=max(maxx,q.x);maxy=max(maxy,q.y);}
    for(auto&h:p.holes) for(auto&q:h){minx=min(minx,q.x);miny=min(miny,q.y);maxx=max(maxx,q.x);maxy=max(maxy,q.y);}
    if(!std::isfinite(minx)||maxx-minx<1e-8||maxy-miny<1e-8) throw runtime_error("INVALID: degenerate polygon footprint");
    for(auto&q:p.outer){q.x-=minx;q.y-=miny;}
    for(auto&h:p.holes) for(auto&q:h){q.x-=minx;q.y-=miny;}
    ensure_winding(p.outer,true);
    for(auto&h:p.holes) ensure_winding(h,false);
    auto rot_min=[&](vector<Vec2>& v){
        if(v.empty())return; size_t best=0; for(size_t i=1;i<v.size();++i){ if(v[i].x<v[best].x-1e-10||(fabs(v[i].x-v[best].x)<=1e-10&&v[i].y<v[best].y))best=i; }
        rotate(v.begin(),v.begin()+best,v.end());
    };
    rot_min(p.outer); for(auto&h:p.holes) rot_min(h);
    sort(p.holes.begin(),p.holes.end(),[](const vector<Vec2>&a,const vector<Vec2>&b){
        if(a.empty()||b.empty())return a.size()>b.size();
        if(fabs(a[0].x-b[0].x)>1e-10)return a[0].x<b[0].x;
        return a[0].y<b[0].y;
    });
}
static bool point_in_contour(const Vec2& p,const vector<Vec2>& poly,double tol=1e-8,int* boundary=nullptr){
    bool in=false; int bd=0; size_t n=poly.size();
    for(size_t i=0;i<n;++i){
        Vec2 a=poly[i], b=poly[(i+1)%n]; Vec2 ab=b-a, ap=p-a;
        double cr=cross2(ab,ap), l=len2(ab);
        if(l>0 && fabs(cr)/l<=tol && dot2(ap,ab)>=-tol && dot2(p-b,ab)<=tol){ bd=1; }
        if(((a.y>p.y)!=(b.y>p.y))){
            double xint=a.x+(p.y-a.y)*(b.x-a.x)/(b.y-a.y);
            if(xint>p.x) in=!in;
        }
    }
    if(boundary)*boundary=bd;
    return in;
}
// -1 outside, 0 on boundary, +1 strictly inside filled footprint (outer minus holes)
static int point_in_poly(const Vec2& p,const Poly& poly,double tol=1e-8){
    if (poly.curve) return curve_geom::point_in_profile(*poly.curve,p,tol);
    int bo=0; if(!point_in_contour(p,poly.outer,tol,&bo)) return -1;
    if(bo) return 0;
    for(auto&h:poly.holes){ int bh=0; bool hin=point_in_contour(p,h,tol,&bh); if(bh)return 0; if(hin)return -1; }
    return 1;
}
static bool segments_touch(const Vec2&a,const Vec2&b,const Vec2&c,const Vec2&d,double tol,Vec2*out);
static vector<pair<Vec2,Vec2>> all_edges(const Poly& p);

static void add_unique_point(vector<Vec2>& pts, Vec2 q, double tol) {
    for (Vec2 r : pts) if (dist2(q,r)<=tol) return;
    pts.push_back(q);
}

static vector<Vec2> line_poly_contact_points(Vec2 a, Vec2 b, const Poly& poly, double tol) {
    vector<Vec2> pts;
    if (poly.curve) {
        auto line=curve_geom::Edge::line(a,b);
        auto scan_ring=[&](const curve_geom::Ring& ring) {
            for (const auto& e : ring.edges) {
                auto hits=curve_geom::edge_intersections(line,e,tol);
                for (Vec2 q : hits) add_unique_point(pts,q,tol);
            }
        };
        scan_ring(poly.curve->outer);
        for (const auto& h : poly.curve->holes) scan_ring(h);
    } else {
        for (const auto& e : all_edges(poly)) {
            Vec2 q;
            if (segments_touch(a,b,e.first,e.second,tol,&q)) add_unique_point(pts,q,tol);
        }
    }
    if (pts.empty()) {
        if (point_in_poly(a,poly,tol)>=0) add_unique_point(pts,a,tol);
        else if (point_in_poly(b,poly,tol)>=0) add_unique_point(pts,b,tol);
    }
    return pts;
}

static vector<Vec2> curve_face_overlap_witnesses(const Poly& A, const Poly& B,
                                                  double tol) {
    vector<Vec2> pts;
    const auto& ca=effective_curve(A);
    const auto& cb=effective_curve(B);
    for (Vec2 q : curve_geom::profile_boundary_intersections(ca,cb,tol))
        add_unique_point(pts,q,tol);
    auto scan=[&](const curve_geom::Profile& source, const Poly& target) {
        auto scan_ring=[&](const curve_geom::Ring& ring) {
            for (const auto& e : ring.edges) {
                for (double t : {0.0,0.25,0.5,0.75,1.0}) {
                    Vec2 q=e.point(t);
                    if (point_in_poly(q,target,tol)>=0) add_unique_point(pts,q,tol);
                }
            }
        };
        scan_ring(source.outer);
        for (const auto& h : source.holes) scan_ring(h);
    };
    scan(ca,B);
    scan(cb,A);
    if (pts.size()<2) {
        if (auto q=curve_geom::profile_interior_point(ca,tol))
            if (point_in_poly(*q,B,tol)>=0) add_unique_point(pts,*q,tol);
        if (auto q=curve_geom::profile_interior_point(cb,tol))
            if (point_in_poly(*q,A,tol)>=0) add_unique_point(pts,*q,tol);
    }
    return pts;
}

static bool segments_proper_intersection(const Vec2&a,const Vec2&b,const Vec2&c,const Vec2&d,Vec2*out=nullptr){
    Vec2 r=b-a,s=d-c; double den=cross2(r,s);
    if(fabs(den)<1e-12) return false;
    Vec2 ac=c-a; double t=cross2(ac,s)/den, u=cross2(ac,r)/den;
    if(t>1e-10&&t<1-1e-10&&u>1e-10&&u<1-1e-10){ if(out)*out=a+r*t; return true; }
    return false;
}
static bool segments_touch(const Vec2&a,const Vec2&b,const Vec2&c,const Vec2&d,double tol,Vec2*out=nullptr){
    Vec2 r=b-a,s=d-c; double rl=len2(r), sl=len2(s);
    if(rl<tol&&sl<tol){ if(dist2(a,c)<=tol){if(out)*out=(a+c)*0.5;return true;} return false; }
    if(rl<tol){ double u=dot2(a-c,s)/(sl*sl); if(u>=-tol/sl&&u<=1+tol/sl){Vec2 q=c+s*u;if(dist2(a,q)<=tol){if(out)*out=a;return true;}} return false; }
    if(sl<tol) return segments_touch(c,d,a,b,tol,out);
    double den=cross2(r,s);
    if(fabs(den)>1e-12*rl*sl){
        Vec2 ac=c-a; double t=cross2(ac,s)/den,u=cross2(ac,r)/den;
        if(t>=-tol/rl&&t<=1+tol/rl&&u>=-tol/sl&&u<=1+tol/sl){ if(out)*out=a+r*t; return true; }
        return false;
    }
    // Collinear: check projections onto r.
    double u0=dot2(c-a,r)/(rl*rl), u1=dot2(d-a,r)/(rl*rl);
    double lo=max(0.0,min(u0,u1)), hi=min(1.0,max(u0,u1));
    if(hi+ tol/rl < lo) return false;
    // Ensure the lines are near each other (they are collinear only if c,d lie on line a-b).
    double d0=fabs(cross2(r,c-a))/rl, d1=fabs(cross2(r,d-a))/rl;
    if(min(d0,d1)>tol && max(d0,d1)>tol) return false;
    double mid=0.5*(lo+hi); if(out)*out=a+r*mid; return true;
}
static vector<pair<Vec2,Vec2>> all_edges(const Poly& p){
    vector<pair<Vec2,Vec2>> e;
    for(size_t i=0;i<p.outer.size();++i)e.push_back({p.outer[i],p.outer[(i+1)%p.outer.size()]});
    for(auto&h:p.holes) for(size_t i=0;i<h.size();++i)e.push_back({h[i],h[(i+1)%h.size()]});
    return e;
}
static bool bbox_overlap2(const Poly&a,const Poly&b,double tol){
    if (a.curve||b.curve) {
        const auto& ca=effective_curve(a);
        const auto& cb=effective_curve(b);
        return ca.bounds().overlaps(cb.bounds(),tol);
    }
    Vec2 amin{1e300,1e300},amax{-1e300,-1e300},bmin{1e300,1e300},bmax{-1e300,-1e300};
    for(auto&q:a.outer){amin.x=min(amin.x,q.x);amin.y=min(amin.y,q.y);amax.x=max(amax.x,q.x);amax.y=max(amax.y,q.y);}
    for(auto&q:b.outer){bmin.x=min(bmin.x,q.x);bmin.y=min(bmin.y,q.y);bmax.x=max(bmax.x,q.x);bmax.y=max(bmax.y,q.y);}
    return amin.x<=bmax.x+tol&&bmin.x<=amax.x+tol&&amin.y<=bmax.y+tol&&bmin.y<=amax.y+tol;
}
// Filled-footprint intersection with positive area.  This is intentionally conservative
// for boundary-only contact: it returns false for a shared edge/point.
static bool footprint_overlap_positive(const Poly& A,const Poly& B,double tol){
    if(!bbox_overlap2(A,B,tol)) return false;
    if (A.curve||B.curve)
        return curve_geom::profiles_overlap(effective_curve(A),effective_curve(B),tol);
    auto ea=all_edges(A), eb=all_edges(B);
    for(auto&[a,b]:ea) for(auto&[c,d]:eb){
        Vec2 ip;
        if(segments_proper_intersection(a,b,c,d,&ip)) return true;
        Vec2 r=b-a; double rl=len2(r);
        if(rl<1e-9) continue;
        Vec2 n=perp_left(r); // interior side for CCW outer; for holes we also use edge orientation normalized by normalize_poly
        double nlen=len2(n); if(nlen>0)n=n/nlen;
        // Collinear overlapping boundary: sample just inside A and test B.
        Vec2 dummy;
        if(segments_touch(a,b,c,d,tol,&dummy) && fabs(cross2(r,d-c))/(rl*max(1e-12,len2(d-c)))<1e-7){
            Vec2 sample=dummy+n*1e-5;
            if(point_in_poly(sample,B,1e-7)>0) return true;
            Vec2 r2=d-c; Vec2 n2=perp_left(r2); double l2=len2(n2); if(l2>0)n2=n2/l2;
            Vec2 sample2=dummy+n2*1e-5;
            if(point_in_poly(sample2,A,1e-7)>0) return true;
        }
    }
    for(auto&q:A.outer) if(point_in_poly(q,B,tol)>0) return true;
    for(auto&h:A.holes) for(auto&q:h) if(point_in_poly(q,B,tol)>0) return true;
    for(auto&q:B.outer) if(point_in_poly(q,A,tol)>0) return true;
    for(auto&h:B.holes) for(auto&q:h) if(point_in_poly(q,A,tol)>0) return true;
    return false;
}
static string fmt_num(double x){
    if(fabs(x)<5e-13)x=0; ostringstream o; o<<setprecision(12)<<x; return o.str();
}
static string poly_key(const Poly& p,double h){
    ostringstream o; o<<"h"<<fmt_num(h)<<";o";
    for(auto&q:p.outer)o<<fmt_num(q.x)<<","<<fmt_num(q.y)<<";";
    o<<"H"; for(auto&hole:p.holes){o<<"[";for(auto&q:hole)o<<fmt_num(q.x)<<","<<fmt_num(q.y)<<";";o<<"]";}
    return o.str();
}

struct SideFace {
    Vec2 normal;      // outward normal in footprint XY
    Vec2 a,b;         // finite segment of the face in footprint coordinates
    double offset=0;  // normal dot x = offset
    double fit_error=0;
};

// Typed candidate-generation contacts.  These are deliberately independent of
// Poly: fitted line/arc/circle primitives steer candidate generation, while
// every final bounds/collision/support check continues to use the original
// outer/holes polygon verbatim.
struct LineContact {
    Vec2 p0{},p1{};
    Vec2 normal{};      // outward normal of the material boundary
    double offset=0;    // normal dot x = offset for the infinite line
    double max_error=0;
};
struct ArcContact {
    Vec2 center{};
    double radius=0;
    double start_angle=0; // radians, same convention as atan2(y,x)
    double end_angle=0;
    double sweep=0;       // signed radians
    bool ccw=true;
    int side=1;           // +1: material lies on the -radial side; -1: on +radial
    double max_error=0;
};
struct CircleContact {
    Vec2 center{};
    double radius=0;
    int side=1;
    double max_error=0;
};
using ContactPrimitive = variant<LineContact,ArcContact,CircleContact>;

static double wrap_angle_0_2pi(double a) {
    const double two_pi=2.0*PI;
    a=fmod(a,two_pi);
    if(a<0) a+=two_pi;
    return a;
}
static bool angle_on_arc(double angle,const ArcContact& arc,double angular_slack=1e-7) {
    const double span=fabs(arc.sweep);
    if(span>=2.0*PI-1e-7) return true;
    if(span<=1e-12) return false;
    if(arc.sweep>=0) return wrap_angle_0_2pi(angle-arc.start_angle)<=span+angular_slack;
    return wrap_angle_0_2pi(arc.start_angle-angle)<=span+angular_slack;
}
static pair<Vec2,Vec2> contact_primitive_bounds(const ContactPrimitive& primitive) {
    Vec2 lo{1e300,1e300},hi{-1e300,-1e300};
    auto add=[&](Vec2 q) { lo.x=min(lo.x,q.x);lo.y=min(lo.y,q.y);hi.x=max(hi.x,q.x);hi.y=max(hi.y,q.y); };
    visit([&](const auto& contact) {
        using T=decay_t<decltype(contact)>;
        if constexpr(is_same_v<T,LineContact>) {
            add(contact.p0); add(contact.p1);
        } else if constexpr(is_same_v<T,ArcContact>) {
            auto add_angle=[&](double angle) {
                add(contact.center+Vec2{cos(angle),sin(angle)}*contact.radius);
            };
            add_angle(contact.start_angle);
            add_angle(contact.start_angle+contact.sweep);
            for (double angle : {0.0,0.5*PI,PI,1.5*PI})
                if(angle_on_arc(angle,contact)) add_angle(angle);
        } else {
            add(contact.center+Vec2{contact.radius,contact.radius});
            add(contact.center-Vec2{contact.radius,contact.radius});
        }
    },primitive);
    if(lo.x>hi.x) return {{0,0},{0,0}};
    return {lo,hi};
}
static ArcContact arc_normal_span(ArcContact arc) {
    if(arc.side<0) {
        arc.start_angle+=PI;
        arc.end_angle+=PI;
    }
    return arc;
}
static bool arc_normal_spans_can_oppose(const ArcContact& first,const ArcContact& second,
                                       double angular_slack) {
    const ArcContact a=arc_normal_span(first);
    ArcContact b=arc_normal_span(second);
    b.start_angle+=PI;
    b.end_angle+=PI;
    return angle_on_arc(wrap_angle_0_2pi(b.start_angle),a,angular_slack) ||
           angle_on_arc(wrap_angle_0_2pi(a.start_angle),b,angular_slack) ||
           angle_on_arc(wrap_angle_0_2pi(b.end_angle),a,angular_slack) ||
           angle_on_arc(wrap_angle_0_2pi(a.end_angle),b,angular_slack);
}
static Vec2 rotate_vec2(Vec2 q,double c,double s) {
    return {c*q.x-s*q.y,s*q.x+c*q.y};
}
static Vec2 unrotate_vec2(Vec2 q,double c,double s) {
    return {c*q.x+s*q.y,-s*q.x+c*q.y};
}
static ContactPrimitive transform_contact(const ContactPrimitive& primitive,double c,double s,Vec2 origin) {
    return visit([&](const auto& contact)->ContactPrimitive {
        using T=decay_t<decltype(contact)>;
        if constexpr(is_same_v<T,LineContact>) {
            LineContact out=contact;
            out.p0=rotate_vec2(out.p0,c,s)+origin;
            out.p1=rotate_vec2(out.p1,c,s)+origin;
            out.normal=rotate_vec2(out.normal,c,s);
            out.offset=dot2(out.normal,out.p0);
            return out;
        } else if constexpr(is_same_v<T,ArcContact>) {
            ArcContact out=contact;
            out.center=rotate_vec2(out.center,c,s)+origin;
            const double turn=atan2(s,c);
            out.start_angle+=turn;
            out.end_angle+=turn;
            return out;
        } else {
            CircleContact out=contact;
            out.center=rotate_vec2(out.center,c,s)+origin;
            return out;
        }
    },primitive);
}

// A single algebraic contact constraint on the unknown translation t.
//   Line:   normal dot t = offset
//   Circle: |t-center| = radius
// Pair solving below is the common kernel for line-line, line-arc,
// arc-line, arc-arc, circle-line, circle-arc and circle-circle candidates.
struct ContactLocus {
    enum class Kind { Line, Circle };
    Kind kind=Kind::Line;
    Vec2 normal{};
    double offset=0;
    Vec2 center{};
    double radius=0;
    static ContactLocus line(Vec2 normal,double offset) {
        ContactLocus out; out.kind=Kind::Line;
        const double length=len2(normal);
        if(length>GEOM_EPS) { normal=normal/length; offset/=length; }
        out.normal=normal; out.offset=offset; return out;
    }
    static ContactLocus circle(Vec2 center,double radius) {
        ContactLocus out; out.kind=Kind::Circle; out.center=center; out.radius=radius; return out;
    }
};
static vector<Vec2> solve_contact_loci(const ContactLocus& first,const ContactLocus& second) {
    vector<Vec2> out;
    const auto line_line=[&] {
        const double det=cross2(first.normal,second.normal);
        if(fabs(det)<1e-10) return;
        out.push_back(Vec2{(first.offset*second.normal.y-first.normal.y*second.offset)/det,
                           (first.normal.x*second.offset-first.offset*second.normal.x)/det});
    };
    const auto line_circle=[&](const ContactLocus& line,const ContactLocus& circle) {
        Vec2 normal=line.normal;
        const double nl=len2(normal);
        if(nl<=GEOM_EPS) return;
        normal=normal/nl;
        const double signed_distance=dot2(normal,circle.center)-line.offset/nl;
        const double h2=circle.radius*circle.radius-signed_distance*signed_distance;
        const Vec2 foot=circle.center-normal*signed_distance;
        const double tol=max(1e-8,1e-7*max(1.0,circle.radius));
        if(h2<-tol) return;
        if(fabs(h2)<=tol) { out.push_back(foot); return; }
        const Vec2 tangent=perp_left(normal)*sqrt(max(0.0,h2));
        out.push_back(foot+tangent); out.push_back(foot-tangent);
    };
    if(first.kind==ContactLocus::Kind::Line && second.kind==ContactLocus::Kind::Line) {
        line_line();
    } else if(first.kind==ContactLocus::Kind::Line && second.kind==ContactLocus::Kind::Circle) {
        line_circle(first,second);
    } else if(first.kind==ContactLocus::Kind::Circle && second.kind==ContactLocus::Kind::Line) {
        line_circle(second,first);
    } else {
        const double dx=second.center.x-first.center.x,dy=second.center.y-first.center.y;
        const double distance=hypot(dx,dy);
        const double tol=max(1e-8,1e-7*max({1.0,first.radius,second.radius,distance}));
        if(distance<=tol) return out;
        const double along=(first.radius*first.radius-second.radius*second.radius+distance*distance)/
                           (2.0*distance);
        const double h2=first.radius*first.radius-along*along;
        if(h2<-tol) return out;
        const Vec2 direction{dx/distance,dy/distance};
        const Vec2 base=first.center+direction*along;
        if(fabs(h2)<=tol) { out.push_back(base); return out; }
        const Vec2 tangent=perp_left(direction)*sqrt(max(0.0,h2));
        out.push_back(base+tangent); out.push_back(base-tangent);
    }
    return out;
}

static vector<SideFace> build_side_faces(const Poly& p){
    vector<SideFace> out;
    auto append=[&](Vec2 a,Vec2 b) {
        Vec2 e=b-a; double l=len2(e); if(l<1e-9)return;
        Vec2 nrm=perp_right(e)/l; double off=dot2(nrm,a);
        if(!out.empty()){
            SideFace& f=out.back();
            if(dot2(f.normal,nrm)>1-1e-9 && fabs(f.offset-off)<=1e-7 && dist2(f.b,a)<=1e-7){
                f.b=b; return;
            }
        }
        out.push_back({nrm,a,b,off});
    };
    if (p.curve) {
        // Arc edges are not silently converted into chords. Typed line/arc
        // contacts are generated directly from the curve profile instead.
        auto process_ring=[&](const curve_geom::Ring& ring) {
            for (const auto& e : ring.edges)
                if (e.is_line()) append(e.a,e.b);
        };
        process_ring(p.curve->outer);
        for (const auto& h : p.curve->holes) process_ring(h);
    } else {
        auto process=[&](const vector<Vec2>& contour){
            size_t n=contour.size(); if(n<3)return;
            for(size_t i=0;i<n;++i) append(contour[i],contour[(i+1)%n]);
        };
        process(p.outer);
        for(auto&h:p.holes) process(h);
    }
    if(out.size()>=2){
        SideFace&f=out.front(); SideFace&l=out.back();
        if(dot2(f.normal,l.normal)>1-1e-9&&fabs(f.offset-l.offset)<=1e-7&&dist2(l.b,f.a)<=1e-7){ l.b=f.b; out.erase(out.begin()); }
    }
    return out;
}

struct OrientedShape {
    Poly footprint;                 // translated so bbox min is (0,0)
    vector<SideFace> sides;
    unordered_map<int,vector<size_t>> side_normal_buckets; // angle bucket -> side indices
    double height=0;
    double bboxW=0,bboxD=0;
    array<double,16> transform{};   // maps original local shape coords -> oriented local coords
    string orient_key;
};
static constexpr int NORMAL_BUCKETS=4096;
static int normal_bucket_index(const Vec2&n){
    double a=atan2(n.y,n.x);if(a<0)a+=2*PI;int k=(int)floor(a*(double)NORMAL_BUCKETS/(2*PI));
    k%=NORMAL_BUCKETS;if(k<0)k+=NORMAL_BUCKETS;return k;
}
static void build_normal_buckets(OrientedShape&o){
    o.side_normal_buckets.clear();
    for(size_t i=0;i<o.sides.size();++i)o.side_normal_buckets[normal_bucket_index(o.sides[i].normal)].push_back(i);
}
struct ShapeDef {
    enum class Kind { Box, PolygonExtrusion } kind=Kind::PolygonExtrusion;
    string version_id;
    // Local normalized polygon; for Box this is the rectangle footprint.
    Poly base_poly;
    double height=0;
    Vec3 base_box_size{};
    Json original_geometry;
    // Optional line/arc/circle annotations.  Never used as collision geometry.
    ContourFeatureSet contour_features;
};
struct Version {
    ShapeDef shape;
    vector<OrientedShape> orientations;
    bool capacity_valid=true;
    string capacity_reason;
    // Some input containers provide precomputed conservative cavity capacity
    // and/or measured inner dimensions.  When supplied, these override the
    // generic wall/bottom/lid formula for content-capacity validation.
    double declared_capacity_ml=-1.0;
    bool has_declared_inner=false;
    Vec3 declared_inner{0,0,0};
    string capacity_source;
};
struct AdjustableSpec {
    bool present=false;
    double required_volume_ml=0;
    Vec3 min_inner{0,0,0};
    double wall_mm=0;
    double bottom_mm=0;
    double lid_mm=0;
    string container_note;
};
struct PartType {
    string id,name,group;
    int quantity=0;
    int phase=0; // 0 public boards, 1 fixed containers, 2 adjustable containers
    vector<Version> versions;
    AdjustableSpec adjustable;
    Json original_part;
    Vec3 volume_bbox_per_version;
    // Cheap deterministic type-order metrics (computed after orientations and
    // fixed-box dimensions are known).  These are heuristic only.
    size_t placeable_version_count=0;
    size_t static_fit_orientation_count=0;
    size_t static_total_orientation_count=0;
    double static_max_bbox_volume=0;
    double static_min_bbox_volume=0;
};
struct SearchConfig {
    int threads=8;
    double time_budget_sec=0.0;
    size_t beam_width=64;
    size_t max_candidates_per_state=512;
    size_t probe_candidates=64;
    size_t probe_shortlist=4;
    size_t probe_attempt_budget=16384;
    size_t expansion_attempt_budget=32768;
    bool multi_type_branch=false;
    size_t max_type_branches=1;
    size_t max_expansions=0; // 0 unlimited
    size_t max_solutions=5;
    size_t max_local_states=24;
    double sample_step_mm=1.0;
    double contact_tol_mm=0.05;
    double collision_eps_mm=1e-6;
    double point_distinct_eps_mm=1e-3;
    size_t memory_budget_mb=512;
    size_t checkpoint_every_layers=1;
    size_t max_states_per_height_bucket=2;
    bool produce_scad=true;
    unsigned seed=1;
    // Optional bounded retry: when the survivor beam empties after truncated
    // candidate/probe coverage, re-expand the same parent layer with larger
    // coverage budgets instead of silently treating the run as exhaustive.
    bool retry_on_exhaustion=false;
    bool retry_restart_from_root=false;
    size_t retry_limit=32;
    double retry_scale=2.0;
    Json extra;
};
struct Problem {
    string input_version="1";
    double boxL=0,boxW=0,boxH=0;
    double max_lid_mm=10.0;
    double zmax=0;
    vector<PartType> parts;
    SearchConfig cfg;
    string source_path;
    string full_hash, fixed_hash;
    Json raw_input;
    vector<string> limitations;
    vector<string> ignored_type_ids;
    int first_adjustable_phase=2;
};

static Vec3 read_size3(const Json& j,const string& where){
    if(!j.is_arr()||j.a().size()!=3) throw runtime_error("INVALID: "+where+" must be [x,y,z]");
    Vec3 v(j.a()[0].n(),j.a()[1].n(),j.a()[2].n());
    if(v.x<=0||v.y<=0||v.z<=0||!std::isfinite(v.x)||!std::isfinite(v.y)||!std::isfinite(v.z))
        throw runtime_error("INVALID: "+where+" dimensions must be finite and >0");
    return v;
}
static vector<Vec2> read_points(const Json& j,const string& where){
    if(!j.is_arr()) throw runtime_error("INVALID: "+where+" must be array of [x,y]");
    vector<Vec2> p; for(auto&q:j.a()){ if(!q.is_arr()||q.a().size()!=2) throw runtime_error("INVALID: "+where+" point must be [x,y]"); p.push_back({q.a()[0].n(),q.a()[1].n()}); }
    return p;
}

static double contour_polyline_length(const vector<Vec2>& points){
    double length=0;
    for(size_t i=1;i<points.size();++i) length+=dist2(points[i-1],points[i]);
    return length;
}
static ContourFeature parse_contour_feature(const Json& j,const string& where){
    if(!j.is_obj()) throw runtime_error("INVALID: "+where+" must be an object");
    ContourFeature f;
    string kind=j.at("type").s();
    if(kind=="line"){
        f.kind=ContourFeature::Kind::Line;
        f.p0={j.at("p0").a()[0].n(),j.at("p0").a()[1].n()};
        f.p1={j.at("p1").a()[0].n(),j.at("p1").a()[1].n()};
        if(!isfinite(f.p0.x)||!isfinite(f.p0.y)||!isfinite(f.p1.x)||!isfinite(f.p1.y))
            throw runtime_error("INVALID: nonfinite line feature in "+where);
        f.length_mm=dist2(f.p0,f.p1);
        if(f.length_mm<=1e-12) throw runtime_error("INVALID: zero-length line feature in "+where);
        f.points={f.p0,f.p1};
    }else if(kind=="arc"||kind=="circle"){
        f.kind=kind=="arc" ? ContourFeature::Kind::Arc : ContourFeature::Kind::Circle;
        const Json& cj=j.at("center");
        if(!cj.is_arr()||cj.a().size()!=2) throw runtime_error("INVALID: "+where+" feature center must be [x,y]");
        f.center={cj.a()[0].n(),cj.a()[1].n()};
        f.radius=j.at("radius_mm").n();
        f.start_angle_deg=j.at("start_angle_deg").n(0.0);
        f.end_angle_deg=j.at("end_angle_deg").n(f.start_angle_deg+(f.kind==ContourFeature::Kind::Circle?360.0:0.0));
        f.sweep_deg=j.at("sweep_deg").n(f.end_angle_deg-f.start_angle_deg);
        f.ccw=j.at("ccw").b(true);
        if(j.has("start")&&j.at("start").is_arr()&&j.at("start").a().size()==2)
            f.arc_start={j.at("start").a()[0].n(),j.at("start").a()[1].n()};
        else
            f.arc_start={f.center.x+f.radius*cos(f.start_angle_deg*PI/180.0),
                         f.center.y+f.radius*sin(f.start_angle_deg*PI/180.0)};
        if(j.has("end")&&j.at("end").is_arr()&&j.at("end").a().size()==2)
            f.arc_end={j.at("end").a()[0].n(),j.at("end").a()[1].n()};
        else
            f.arc_end={f.center.x+f.radius*cos(f.end_angle_deg*PI/180.0),
                       f.center.y+f.radius*sin(f.end_angle_deg*PI/180.0)};
        if(!isfinite(f.center.x)||!isfinite(f.center.y)||!isfinite(f.radius)||f.radius<=0||
           !isfinite(f.sweep_deg)||fabs(f.sweep_deg)<=1e-9)
            throw runtime_error("INVALID: arc/circle feature needs finite positive radius and nonzero sweep in "+where);
        double radians=fabs(f.sweep_deg)*PI/180.0;
        f.length_mm=f.radius*radians;
    }else if(kind=="polyline"){
        f.kind=ContourFeature::Kind::Polyline;
        f.points=read_points(j.at("polyline"),where+".polyline");
        f.length_mm=contour_polyline_length(f.points);
        if(f.points.size()<2||f.length_mm<=1e-12)
            throw runtime_error("INVALID: degenerate polyline feature in "+where);
    }else{
        throw runtime_error("INVALID: unsupported contour feature type '"+kind+"' in "+where);
    }
    f.max_error_mm=j.at("max_error_mm").n(0.0);
    if(!isfinite(f.max_error_mm)||f.max_error_mm<0)
        throw runtime_error("INVALID: bad contour feature max_error_mm in "+where);
    f.candidate_anchor=j.at("candidate_anchor").b(true);
    return f;
}
static ContourFeatureSet parse_contour_feature_set(const Json& j,const string& where){
    ContourFeatureSet out;
    if(j.is_null()) return out;
    if(!j.is_obj()) throw runtime_error("INVALID: "+where+" contour_features must be an object");
    out.present=true;
    out.source_schema=j.at("schema").s("");
    out.tolerance_mm=j.at("tolerance_mm").n(0.0);
    const Json& rings=j.at("rings");
    if(!rings.is_arr()) throw runtime_error("INVALID: "+where+" contour_features.rings must be an array");
    bool saw_outer=false;
    for(const auto& ringj:rings.a()){
        if(!ringj.is_obj()) throw runtime_error("INVALID: "+where+" contour_features ring must be an object");
        string ring=ringj.at("ring").s();
        const Json& fs=ringj.at("features");
        if(!fs.is_arr()) throw runtime_error("INVALID: "+where+" contour_features ring features must be an array");
        vector<ContourFeature> parsed;
        for(size_t i=0;i<fs.a().size();++i)
            parsed.push_back(parse_contour_feature(fs.a()[i],where+" contour feature "+ring+"["+to_string(i)+"]"));
        if(ring=="outer"){
            if(saw_outer) throw runtime_error("INVALID: duplicate outer contour feature ring in "+where);
            out.outer=move(parsed); saw_outer=true;
        }else if(ring.rfind("hole",0)==0){
            string suffix=ring.substr(4);
            if(suffix.empty()||suffix.find_first_not_of("0123456789")!=string::npos)
                throw runtime_error("INVALID: bad hole ring name '"+ring+"' in "+where);
            size_t index=static_cast<size_t>(stoull(suffix));
            if(out.holes.size()<=index) out.holes.resize(index+1);
            if(!out.holes[index].empty()) throw runtime_error("INVALID: duplicate "+ring+" features in "+where);
            out.holes[index]=move(parsed);
        }else{
            throw runtime_error("INVALID: unsupported feature ring name '"+ring+"' in "+where);
        }
    }
    if(!saw_outer) throw runtime_error("INVALID: contour_features is missing the outer ring in "+where);
    return out;
}
static size_t contour_feature_primitive_count(const ContourFeatureSet& set) {
    size_t count=0;
    auto add_ring=[&](const vector<ContourFeature>& ring) {
        for(const auto& f : ring) {
            if(f.kind==ContourFeature::Kind::Polyline)
                count+=f.points.size()>1 ? f.points.size()-1 : 1;
            else
                ++count;
        }
    };
    add_ring(set.outer);
    for(const auto& hole : set.holes) add_ring(hole);
    return count;
}
static constexpr size_t MAX_FITTED_PRIMITIVES_PER_PART=15;
static ContourFeatureSet translated_contour_features(ContourFeatureSet set,double dx,double dy){
    if(!set.present) return set;
    auto shift=[](Vec2& q,double x,double y){q.x-=x;q.y-=y;};
    auto shift_feature=[&](ContourFeature& f){
        shift(f.p0,dx,dy); shift(f.p1,dx,dy); shift(f.center,dx,dy);
        shift(f.arc_start,dx,dy); shift(f.arc_end,dx,dy);
        for(auto& q:f.points) shift(q,dx,dy);
    };
    for(auto& f:set.outer) shift_feature(f);
    for(auto& h:set.holes) for(auto& f:h) shift_feature(f);
    return set;
}
static ContourFeatureSet mirrored_contour_features(const ContourFeatureSet& set){
    if(!set.present) return set;
    ContourFeatureSet out=set;
    auto mirror=[](Vec2& q){q.x=-q.x;};
    auto mirror_feature=[&](ContourFeature& f){
        mirror(f.p0); mirror(f.p1); mirror(f.center); mirror(f.arc_start); mirror(f.arc_end);
        for(auto& q:f.points) mirror(q);
        if(f.kind==ContourFeature::Kind::Arc||f.kind==ContourFeature::Kind::Circle){
            // Reflection changes the traversal direction.  Recompute angles
            // from the mirrored endpoints and flip the signed sweep so anchor
            // sampling stays on the mirrored arc.
            if(f.kind==ContourFeature::Kind::Arc){
                f.start_angle_deg=atan2(f.arc_start.y-f.center.y,f.arc_start.x-f.center.x)*180.0/PI;
                f.sweep_deg=-f.sweep_deg;
                f.end_angle_deg=f.start_angle_deg+f.sweep_deg;
            }
            f.ccw=!f.ccw;
        }
    };
    for(auto& f:out.outer) mirror_feature(f);
    for(auto& h:out.holes) for(auto& f:h) mirror_feature(f);
    return out;
}
static ShapeDef parse_shape(const Json& g,const string& version_id){
    ShapeDef s; s.version_id=version_id; s.original_geometry=g;
    string typ=g.at("type").s();
    if(typ=="mesh"||typ=="triangle_mesh"){
        throw runtime_error("UNSUPPORTED: triangle mesh geometry is not implemented in v1 (version "+version_id+"); refusing to approximate it as a box");
    }
    if(typ=="box"||typ=="cuboid"){
        s.kind=ShapeDef::Kind::Box;
        Vec3 sz=read_size3(g.at("size_mm"),"box.size_mm for "+version_id);
        s.base_box_size=sz; s.height=sz.z;
        s.base_poly.outer={{0,0},{sz.x,0},{sz.x,sz.y},{0,sz.y}};
        s.base_poly.holes.clear(); normalize_poly(s.base_poly);
        {
            auto profile=curve_geom::profile_from_point_rings(s.base_poly.outer,s.base_poly.holes);
            s.base_poly.curve=make_shared<const curve_geom::Profile>(profile);
        }
        return s;
    }
    if(typ=="polygon_extrusion"||typ=="extrusion"||typ=="polygon"){
        s.kind=ShapeDef::Kind::PolygonExtrusion;
        Json outerj=g.at("outer"); if(outerj.is_null()) outerj=g.at("polygon");
        if(outerj.is_null()) throw runtime_error("INVALID: polygon_extrusion version "+version_id+" needs outer");
        s.base_poly.outer=read_points(outerj,"outer for "+version_id);
        if(g.at("holes").is_arr()) for(auto&h:g.at("holes").a()) s.base_poly.holes.push_back(read_points(h,"hole for "+version_id));
        s.height=g.at("height_mm").n(-1);
        if(!(s.height>0)) throw runtime_error("INVALID: polygon_extrusion version "+version_id+" needs height_mm>0");
        if(g.has("contour_features")&&!g.at("contour_features").is_null())
            s.contour_features=parse_contour_feature_set(g.at("contour_features"),version_id);
        if(s.contour_features.present) {
            const size_t primitive_count=contour_feature_primitive_count(s.contour_features);
            if(primitive_count>MAX_FITTED_PRIMITIVES_PER_PART)
                throw runtime_error("INVALID: fitted contour has "+to_string(primitive_count)+
                    " primitives for "+version_id+"; maximum is "+
                    to_string(MAX_FITTED_PRIMITIVES_PER_PART));
        }
        const bool fitted_geometry_only=
            g.at("collision_geometry_source").s("").find("fitted")!=string::npos;
        // Features are expressed in the same raw coordinates as outer/holes.
        // normalize_poly() translates the exact polygon; remember that shift
        // so features remain geometrically aligned while never replacing the
        // exact collision contour.
        double feature_shift_x=0,feature_shift_y=0;
        bool have_bounds=false;
        if(!s.contour_features.present){feature_shift_x=0;feature_shift_y=0;}
        else{
            auto extend=[&](const vector<Vec2>& ring){
                for(Vec2 q:ring){
                    if(!have_bounds){feature_shift_x=q.x;feature_shift_y=q.y;have_bounds=true;}
                    else{feature_shift_x=min(feature_shift_x,q.x);feature_shift_y=min(feature_shift_y,q.y);}
                }
            };
            extend(s.base_poly.outer);
            for(const auto& h:s.base_poly.holes) extend(h);
        }
        // Validate simple contours before normalizing.
        auto valid_contour=[&](vector<Vec2> c,const string& what){
            c=clean_contour(c); if(c.size()<3) throw runtime_error("INVALID: degenerate "+what+" for "+version_id);
            for(size_t i=0;i<c.size();++i) for(size_t j=i+1;j<c.size();++j){
                if(j==i+1||(i==0&&j+1==c.size())) continue;
                Vec2 out; if(segments_proper_intersection(c[i],c[(i+1)%c.size()],c[j],c[(j+1)%c.size()],&out))
                    throw runtime_error("INVALID: self-intersecting "+what+" for "+version_id);
            }
        };
        valid_contour(s.base_poly.outer,"outer");
        for(auto&h:s.base_poly.holes) valid_contour(h,"hole");
        normalize_poly(s.base_poly);
        if(poly_area_abs(s.base_poly)<=1e-6) throw runtime_error("INVALID: zero-area polygon for "+version_id);
        if(s.contour_features.present&&have_bounds)
            s.contour_features=translated_contour_features(move(s.contour_features),feature_shift_x,feature_shift_y);
        // Build the authoritative curve profile. Prefer fitted features when
        // they describe a closed ring; otherwise every source edge is still a
        // line segment in the curve model, so collision is never polygon-only.
        {
            curve_geom::Profile profile;
            string why;
            bool fitted=s.contour_features.present &&
                profile_from_contour_features(s.contour_features,profile,why);
            if (!fitted) {
                if (s.contour_features.present)
                    why="fitted contour fallback: "+why;
                profile=curve_geom::profile_from_point_rings(s.base_poly.outer,s.base_poly.holes);
                profile.fit_tolerance_mm=0.0;
                profile.source_has_arcs=false;
            }
            profile.max_error_mm=s.contour_features.present ? s.contour_features.tolerance_mm : 0.0;
            s.base_poly=make_poly_from_curve(profile,g_curve_mesh_tolerance_mm);
            if (!fitted)
                s.contour_features=ContourFeatureSet{};
        }
        // Fitted geometry may contain open notches whose arc approximation
        // slightly crosses the source outer boundary.  Such a ring is still a
        // valid subtraction region for point_in_poly(); only source geometry
        // must satisfy the strict hole-inside-outer invariant.
        if(!fitted_geometry_only) for(auto&h:s.base_poly.holes){
            for(auto&q:h){int b=0;bool in=point_in_contour(q,s.base_poly.outer,1e-6,&b);if(!in&&!b) throw runtime_error("INVALID: hole not inside outer for "+version_id);}
            for(auto&h2:s.base_poly.holes){
                if(&h==&h2)continue;
                for(auto&q:h){int b2=0;if(point_in_contour(q,h2,1e-6,&b2)&&!b2) throw runtime_error("INVALID: nested/overlapping holes for "+version_id);}
                for(auto&[a,b]:all_edges(Poly{h,{}})) for(auto&[c,d]:all_edges(Poly{h2,{}})){Vec2 ip;if(segments_proper_intersection(a,b,c,d,&ip)) throw runtime_error("INVALID: intersecting holes for "+version_id);}
            }
        }
        return s;
    }
    throw runtime_error("UNSUPPORTED: geometry type '"+typ+"' for version "+version_id+"; supported types are box and polygon_extrusion");
}
static array<double,16> mat_identity(){ return {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1}; }
static array<double,16> mat_mul(const array<double,16>&A,const array<double,16>&B){
    array<double,16> C{}; for(int r=0;r<4;++r)for(int c=0;c<4;++c){double s=0;for(int k=0;k<4;++k)s+=A[r*4+k]*B[k*4+c];C[r*4+c]=s;} return C;
}
static Vec3 mat_apply(const array<double,16>&A,const Vec3&p){
    return {A[0]*p.x+A[1]*p.y+A[2]*p.z+A[3], A[4]*p.x+A[5]*p.y+A[6]*p.z+A[7], A[8]*p.x+A[9]*p.y+A[10]*p.z+A[11]};
}
static array<double,16> mat_rot_z(double deg){
    double r=deg*PI/180.0,c=cos(r),s=sin(r); return {c,-s,0,0, s,c,0,0, 0,0,1,0, 0,0,0,1};
}
static array<double,16> mat_rot_x(double deg){
    double r=deg*PI/180.0,c=cos(r),s=sin(r); return {1,0,0,0, 0,c,-s,0, 0,s,c,0, 0,0,0,1};
}
static OrientedShape finish_orientation(const ShapeDef& shape,const vector<array<double,16>>& transforms){
    // Transform all boundary vertices (bottom and top) and find bounds.
    vector<Vec3> verts;
    auto add_contour=[&](const vector<Vec2>& c,double z){for(auto&q:c)verts.push_back({q.x,q.y,z});};
    add_contour(shape.base_poly.outer,0); add_contour(shape.base_poly.outer,shape.height);
    for(auto&h:shape.base_poly.holes){add_contour(h,0);add_contour(h,shape.height);}
    double minx=1e300,miny=1e300,minz=1e300,maxz=-1e300;
    vector<Vec3> tv;
    for(auto&T:transforms){
        tv.clear(); minx=1e300;miny=1e300;minz=1e300;maxz=-1e300;
        for(auto&p:verts){Vec3 q=mat_apply(T,p);tv.push_back(q);minx=min(minx,q.x);miny=min(miny,q.y);minz=min(minz,q.z);maxz=max(maxz,q.z);}
        if(maxz-minz<1e-8) continue;
        OrientedShape o; o.height=maxz-minz;
        // footprint is the projection of all points at z=minz; for vertical prisms this is one face.
        vector<Vec2> outer; for(auto&q:tv) if(fabs(q.z-minz)<=1e-7) outer.push_back({q.x-minx,q.y-miny});
        // dedupe and order by angle around centroid (box case) or preserve polygon order (prism case)
        // Prism: try to recover outer order by matching transformed base contour orientation. Generic angular sort works only for convex.
        // Build from original contour instead, which preserves concavity.
        auto transformed_at_min=[&](const vector<Vec2>& c,double z0){
            vector<Vec2> out;
            for(auto&p:c){Vec3 q=mat_apply(T,{p.x,p.y,z0}); if(fabs(q.z-minz)<=1e-7) out.push_back({q.x-minx,q.y-miny});}
            return out;
        };
        vector<Vec2> outer2=transformed_at_min(shape.base_poly.outer,0);
        if(outer2.size()<3) outer2=transformed_at_min(shape.base_poly.outer,shape.height);
        vector<vector<Vec2>> holes2;
        for(auto&h:shape.base_poly.holes){
            auto hh=transformed_at_min(h,0); if(hh.size()<3) hh=transformed_at_min(h,shape.height);
            if(hh.size()>=3) holes2.push_back(hh);
        }
        if(outer2.size()<3){
            // For a box rotated onto a side, the bottom face is an edge/rectangle; derive its footprint
            // from transformed bottom vertices using a convex hull.
            outer2=outer;
            sort(outer2.begin(),outer2.end(),[](const Vec2&a,const Vec2&b){return a.x<b.x-1e-10||(fabs(a.x-b.x)<=1e-10&&a.y<b.y);});
            outer2.erase(unique(outer2.begin(),outer2.end(),[](const Vec2&a,const Vec2&b){return dist2(a,b)<1e-7;}),outer2.end());
            if(outer2.size()>=3){
                vector<Vec2> hull; for(auto&q:outer2){while(hull.size()>=2&&cross2(hull.back()-hull[hull.size()-2],q-hull.back())<=1e-10)hull.pop_back();hull.push_back(q);} size_t lower=hull.size();
                for(int i=(int)outer2.size()-1;i>=0;--i){auto q=outer2[i];while(hull.size()>lower&&cross2(hull.back()-hull[hull.size()-2],q-hull.back())<=1e-10)hull.pop_back();hull.push_back(q);} hull.pop_back(); outer2=hull;
            }
        }
        o.footprint.outer=outer2; o.footprint.holes=holes2;
        // Normalize XY, making a copy of transform adjusted after knowing bounds.
        double fminx=1e300,fminy=1e300; for(auto&q:o.footprint.outer){fminx=min(fminx,q.x);fminy=min(fminy,q.y);} for(auto&h:o.footprint.holes)for(auto&q:h){fminx=min(fminx,q.x);fminy=min(fminy,q.y);}
        if(o.footprint.outer.empty()) continue;
        for(auto&q:o.footprint.outer){q.x-=fminx;q.y-=fminy;}
        for(auto&h:o.footprint.holes)for(auto&q:h){q.x-=fminx;q.y-=fminy;}
        try{ normalize_poly(o.footprint); }catch(...){continue;}
        // Recover the authoritative line/arc profile in oriented coordinates.
        // Extruded polygons preserve the source XY transform; boxes are always
        // line-only rectangles and use the final footprint ring.
        if (shape.kind==ShapeDef::Kind::PolygonExtrusion && shape.base_poly.curve) {
            const double z0 = fabs(T[8]*0.0+T[9]*0.0+T[10]*0.0+T[11]-minz)<=1e-7 ? 0.0 : shape.height;
            const Vec2 x_axis{T[0],T[4]};
            const Vec2 y_axis{T[1],T[5]};
            const Vec2 origin{T[2]*z0+T[3]-minx-fminx,
                              T[6]*z0+T[7]-miny-fminy};
            auto oriented_curve=curve_geom::transform_profile(*shape.base_poly.curve,x_axis,y_axis,origin);
            curve_geom::normalize_profile_winding(oriented_curve);
            o.footprint=make_poly_from_curve(oriented_curve,g_curve_mesh_tolerance_mm);
        } else {
            auto profile=curve_geom::profile_from_point_rings(o.footprint.outer,o.footprint.holes);
            curve_geom::normalize_profile_winding(profile);
            o.footprint=make_poly_from_curve(profile,g_curve_mesh_tolerance_mm);
        }
        o.bboxW=0;o.bboxD=0; for(auto&q:o.footprint.outer){o.bboxW=max(o.bboxW,q.x);o.bboxD=max(o.bboxD,q.y);}
        if(o.bboxW<1e-8||o.bboxD<1e-8) continue;
        o.sides=build_side_faces(o.footprint);
        build_normal_buckets(o);
        // The footprint was already translated by -(minx,miny) when the transformed
        // bottom contour was extracted, then normalized again by -(fminx,fminy).
        // The exported affine must contain BOTH translations so SCAD/JSON and the
        // solver footprint describe the same world geometry.
        array<double,16> norm=mat_identity();
        norm[3]=-(minx+fminx);
        norm[7]=-(miny+fminy);
        norm[11]=-minz;
        o.transform=mat_mul(norm,T);
        o.orient_key=poly_key(o.footprint,o.height);
        return o;
    }
    throw runtime_error("INVALID: no valid orientation produced for version "+shape.version_id);
}
static double box_down_face_area(const ShapeDef& shape,const array<double,16>& T){
    // T maps local box axes to the global frame.  Find the local axis whose
    // image is the global vertical axis, then the down face is perpendicular
    // to that axis and its area is the product of the other two dimensions.
    Vec3 sz=shape.base_box_size;
    double dims[3]={sz.x,sz.y,sz.z};
    int axis=0;
    for(int a=1;a<3;++a) if(fabs(T[8+a])>fabs(T[8+axis])) axis=a;
    if(fabs(fabs(T[8+axis])-1.0)>1e-7) return 0.0;
    double area=1.0;
    for(int a=0;a<3;++a) if(a!=axis) area*=dims[a];
    return area;
}
static vector<OrientedShape> build_orientations(const ShapeDef& shape,const Json& partj,const SearchConfig& cfg,vector<string>& limitations){
    vector<double> angles;
    if(partj.at("angles_deg").is_arr()) for(auto&x:partj.at("angles_deg").a()) angles.push_back(x.n());
    else if(cfg.extra.at("angles_deg").is_arr()) for(auto&x:cfg.extra.at("angles_deg").a()) angles.push_back(x.n());
    else {
        double step=cfg.extra.at("angle_step_deg").n(90.0); if(step<=0||step>360) throw runtime_error("INVALID: angle_step_deg must be in (0,360]");
        for(double a=0;a<360-1e-9;a+=step) angles.push_back(a);
    }
    if(angles.empty()) angles.push_back(0);
    for(auto&a:angles) if(!std::isfinite(a)) throw runtime_error("INVALID: non-finite angle");
    vector<array<double,16>> bases;
    if(shape.kind==ShapeDef::Kind::PolygonExtrusion){
        string mode=partj.at("orientation_mode").s(cfg.extra.at("orientation_mode").s("top_bottom"));
        if(mode!="top_bottom"&&mode!="top_bottom_down") throw runtime_error("UNSUPPORTED: orientation_mode '"+mode+"' for polygonal extrusion "+shape.version_id+"; v1 supports only top/bottom faces as down faces for extruded polygons");
        limitations.push_back("Polygonal extrusions: only top/bottom logical faces may be down in v1; side-face-down orientations are rejected/not generated (explicit limitation).");
        bases.push_back(mat_identity());
        if(partj.at("allow_flip").b(true)||cfg.extra.at("allow_flip").b(true)) bases.push_back(mat_rot_x(180.0));
    } else {
        string down=partj.at("down_faces").s(cfg.extra.at("down_faces").s("all"));
        if(down!="all") throw runtime_error("UNSUPPORTED: box down_faces='"+down+"' in v1; only 'all' (all six box faces) is implemented");
        // The signed-permutation rotations already cover all axis-aligned box poses.
        angles={0.};
        vector<int> perm={0,1,2};
        do{
            for(int signs=0;signs<8;++signs){
                double R[3][3]{}; for(int r=0;r<3;++r){int c=perm[r];R[r][c]=(signs&(1<<r))?-1.0:1.0;}
                double det=R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1])-R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0])+R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0]);
                if(det>0){ array<double,16> T=mat_identity(); for(int r=0;r<3;++r)for(int c=0;c<3;++c)T[r*4+c]=R[r][c]; bases.push_back(T); }
            }
        }while(next_permutation(perm.begin(),perm.end()));
        limitations.push_back("Boxes: all six local faces are considered; only a logical face with area strictly >100 mm^2 is emitted as a down orientation. Boxes remain parallel to the container axes.");
    }
    vector<OrientedShape> out; unordered_set<string> seen;
    bool anySupportedFace=false;
    for(auto&base:bases) for(double a:angles){
        array<double,16> T=mat_mul(mat_rot_z(a),base);
        double downArea=(shape.kind==ShapeDef::Kind::Box)?box_down_face_area(shape,T):poly_area_abs(shape.base_poly);
        // The task's supported-down-face threshold is STRICTLY greater than
        // 100 mm^2.  A face of exactly 100 mm^2 is intentionally not emitted.
        if(!(downArea>100.0+1e-9)) continue;
        anySupportedFace=true;
        try{
            auto o=finish_orientation(shape,{T});
            if(seen.insert(o.orient_key).second) out.push_back(move(o));
        }catch(const runtime_error&){/* degenerate orientation for symmetric shape; skip */}
    }
    if(!anySupportedFace||out.empty()){
        limitations.push_back("Part version "+shape.version_id+": no supported logical down face with area strictly >100 mm^2; zero orientations were generated and this version cannot be placed under the declared rules.");
        return out;
    }
    return out;
}
static void effective_version_inner_capacity(const PartType&pt,const Version&v,double&ix,double&iy,double&iz,double&cap_ml){
    const auto&A=pt.adjustable;
    if(v.shape.kind==ShapeDef::Kind::Box){
        Vec3 outer=v.shape.base_box_size;
        if(v.has_declared_inner){ix=v.declared_inner.x;iy=v.declared_inner.y;iz=v.declared_inner.z;}
        else {ix=outer.x-2*A.wall_mm;iy=outer.y-2*A.wall_mm;iz=outer.z-A.bottom_mm-(A.lid_mm>0?A.lid_mm:0.0);}
    }else{ix=iy=iz=0;}
    if(v.declared_capacity_ml>=0) cap_ml=v.declared_capacity_ml;
    else cap_ml=(ix>0&&iy>0&&iz>0)?ix*iy*iz/1000.0:0.0;
}
static bool validate_adjustable_version(const PartType& pt,const Version& v,string& reason){
    const auto&A=pt.adjustable;
    if(!A.present) return true;
    if(v.shape.kind!=ShapeDef::Kind::Box){ reason="adjustable container version is not a box; capacity check not defined"; return false; }
    double ix=0,iy=0,iz=0,cap_ml=0;effective_version_inner_capacity(pt,v,ix,iy,iz,cap_ml);
    if(ix<=0||iy<=0||iz<=0){reason="non-positive inner space";return false;}
    if(ix+1e-9<A.min_inner.x||iy+1e-9<A.min_inner.y||iz+1e-9<A.min_inner.z){reason="inner dimensions below minimum";return false;}
    if(cap_ml+1e-7<A.required_volume_ml){reason=string(v.declared_capacity_ml>=0?"declared ":"")+"inner capacity "+fmt_num(cap_ml)+" mL < required "+fmt_num(A.required_volume_ml)+" mL";return false;}
    return true;
}

static uint64_t fnv1a64(const string& s,uint64_t h=1469598103934665603ULL){
    for(unsigned char c:s){h^=c;h*=1099511628211ULL;} return h;
}
static int parse_phase(const Json& j,const string& id){
    if(j.is_num()){ int p=(int)llround(j.n()); if(p>=1&&p<=3) return p-1; }
    if(j.is_str()){
        string s=j.s(); for(auto&c:s)c=(char)tolower((unsigned char)c);
        if(s=="public"||s=="public_board"||s=="common_board"||s=="common"||s=="1")return 0;
        if(s=="fixed"||s=="fixed_box"||s=="fixed_container"||s=="phase1"||s=="2")return 1;
        if(s=="adjustable"||s=="adjustable_box"||s=="adjustable_container"||s=="phase2"||s=="3")return 2;
    }
    throw runtime_error("INVALID: part '"+id+"' has unknown phase; use 1/2/3 or public_board/fixed_box/adjustable_box");
}
static SearchConfig parse_search_config(const Json& j){
    SearchConfig c; if(!j.is_obj()) return c;
    auto getn=[&](const char* k,double def){return j.has(k)?j.at(k).n(def):def;};
    auto geti=[&](const char* k,long long def)->long long{return j.has(k)?(long long)llround(j.at(k).n((double)def)):def;};
    c.threads=(int)geti("threads",8);
    c.time_budget_sec=getn("time_budget_sec",0.0);
    c.beam_width=(size_t)max(1LL,geti("beam_width",64));
    c.max_candidates_per_state=(size_t)max(1LL,geti("max_candidates_per_state",512));
    c.probe_candidates=(size_t)max(1LL,geti("probe_candidates",64));
    c.probe_shortlist=(size_t)max(0LL,geti("probe_shortlist",4));
    c.probe_attempt_budget=(size_t)max(1LL,geti("probe_attempt_budget",16384));
    c.expansion_attempt_budget=(size_t)max(1LL,geti("expansion_attempt_budget",32768));
    c.multi_type_branch=j.has("multi_type_branch")?j.at("multi_type_branch").b(false):false;
    c.max_type_branches=(size_t)max(1LL,geti("max_type_branches",1));
    c.max_expansions=(size_t)max(0LL,geti("max_expansions",0));
    c.max_solutions=(size_t)max(1LL,geti("max_solutions",5));
    c.max_local_states=(size_t)max(0LL,geti("max_local_states",24));
    c.sample_step_mm=getn("sample_step_mm",1.0);
    c.contact_tol_mm=getn("contact_tol_mm",0.05);
    c.collision_eps_mm=getn("collision_eps_mm",1e-6);
    c.point_distinct_eps_mm=getn("point_distinct_eps_mm",1e-3);
    c.memory_budget_mb=(size_t)max(1LL,geti("memory_budget_mb",512));
    c.checkpoint_every_layers=(size_t)max(1LL,geti("checkpoint_every_layers",1));
    c.max_states_per_height_bucket=(size_t)max(1LL,geti("max_states_per_height_bucket",2));
    c.produce_scad=j.has("produce_scad")?j.at("produce_scad").b(true):true;
    c.seed=(unsigned)geti("seed",1);
    c.retry_on_exhaustion=j.has("retry_on_exhaustion")?j.at("retry_on_exhaustion").b(false):false;
    c.retry_restart_from_root=j.has("retry_restart_from_root")?j.at("retry_restart_from_root").b(false):false;
    c.retry_limit=(size_t)max(0LL,geti("retry_limit",32));
    c.retry_scale=getn("retry_scale",2.0);
    c.extra=j;
    if(c.threads<1)c.threads=1;
    if(!(c.sample_step_mm>0)) throw runtime_error("INVALID: sample_step_mm must be >0");
    if(c.contact_tol_mm<0||c.collision_eps_mm<0||c.point_distinct_eps_mm<0) throw runtime_error("INVALID: tolerances must be non-negative");
    if(!isfinite(c.time_budget_sec)||c.time_budget_sec<0)
        throw runtime_error("INVALID: time_budget_sec must be finite and nonnegative (0 is unlimited)");
    if(!(c.retry_scale>1.0)) c.retry_scale=2.0;
    return c;
}
static string make_fixed_hash_json(const Json& raw,const string& input_version){
    Json fx(Json::Object{});
    fx["input_version"]=input_version;
    if(raw.has("box"))fx["box"]=raw.at("box");
    if(raw.has("container"))fx["container"]=raw.at("container");
    if(raw.has("box_inner_size_mm"))fx["box_inner_size_mm"]=raw.at("box_inner_size_mm");
    if(raw.has("geometry_defaults"))fx["geometry_defaults"]=raw.at("geometry_defaults");
    if(raw.at("search").is_obj()){
        Json s(Json::Object{});
        for(const char* k:{"angle_step_deg","angles_deg","orientation_mode","allow_flip","down_faces","contact_tol_mm","collision_eps_mm","point_distinct_eps_mm"})
            if(raw.at("search").has(k))s[k]=raw.at("search").at(k);
        fx["geometry_search"]=s;
    }
    Json fixedParts(Json::Array{});
    for(auto&p:raw.at("parts").a()){
        bool adjustable=p.has("adjustable") && !p.at("adjustable").is_null();
        if(!adjustable) fixedParts.push_back(p);
    }
    fx["fixed_parts"]=fixedParts;
    return json_dump(fx,0);
}
static Problem parse_problem(const Json& raw,const string& source_path,bool build_poses=true){
    Problem pb; pb.raw_input=raw; pb.source_path=source_path;
    pb.input_version=raw.at("input_version").s(raw.at("version").s("1"));
    Json boxj=raw.at("box"); if(boxj.is_null())boxj=raw.at("container");
    Vec3 bsz;
    if(boxj.is_obj()&&boxj.at("inner_size_mm").is_arr()) bsz=read_size3(boxj.at("inner_size_mm"),"box.inner_size_mm");
    else if(raw.at("box_inner_size_mm").is_arr()) bsz=read_size3(raw.at("box_inner_size_mm"),"box_inner_size_mm");
    else throw runtime_error("INVALID: missing box.inner_size_mm [L,W,H]");
    pb.boxL=bsz.x; pb.boxW=bsz.y; pb.boxH=bsz.z;
    double requestedLid=10.0; if(boxj.is_obj()&&boxj.has("max_lid_mm"))requestedLid=boxj.at("max_lid_mm").n(10.0);
    if(requestedLid>10.0+1e-12){ pb.limitations.push_back("Input requested max_lid_mm >10; the hard v1 limit is 10 mm, so it was clamped to 10 mm."); requestedLid=10.0; }
    if(requestedLid<-1e9) throw runtime_error("INVALID: max_lid_mm unreasonable");
    pb.max_lid_mm=requestedLid; pb.zmax=pb.boxH+requestedLid;
    pb.cfg=parse_search_config(raw.at("search"));
    if(raw.at("parts").is_arr()==false) throw runtime_error("INVALID: missing parts array");
    unordered_set<string> ids;
    for(auto&pj:raw.at("parts").a()){
        PartType pt; pt.original_part=pj;
        pt.id=pj.at("id").s(); if(pt.id.empty()) throw runtime_error("INVALID: part missing id");
        if(!ids.insert(pt.id).second) throw runtime_error("INVALID: duplicate part id '"+pt.id+"'");
        pt.name=pj.at("name").s(pt.id); pt.group=pj.at("group").s("");
        long long qty=llround(pj.at("quantity").n(0)); if(qty<=0) throw runtime_error("INVALID: part '"+pt.id+"' quantity must be positive");
        pt.quantity=(int)qty;
        pt.phase=parse_phase(pj.has("phase")?pj.at("phase"):Json(1),pt.id);
        if(pj.has("adjustable")&&pj.at("adjustable").is_obj()){
            pt.adjustable.present=true; const Json&A=pj.at("adjustable");
            pt.adjustable.required_volume_ml=A.at("required_volume_ml").n(0);
            if(pt.adjustable.required_volume_ml<0)throw runtime_error("INVALID: negative required_volume_ml for "+pt.id);
            if(A.at("min_inner_mm").is_arr())pt.adjustable.min_inner=read_size3(A.at("min_inner_mm"),"adjustable.min_inner_mm");
            pt.adjustable.wall_mm=A.at("wall_mm").n(0);
            pt.adjustable.bottom_mm=A.at("bottom_mm").n(0);
            pt.adjustable.lid_mm=A.at("lid_mm").n(0);
            pt.adjustable.container_note=A.at("note").s("");
            if(pt.adjustable.wall_mm<0||pt.adjustable.bottom_mm<0||pt.adjustable.lid_mm<0) throw runtime_error("INVALID: negative wall/bottom/lid thickness for "+pt.id);
        }
        vector<Json> versionJsons;
        if(pj.at("versions").is_arr()&&!pj.at("versions").a().empty()){
            for(auto&v:pj.at("versions").a()) versionJsons.push_back(v);
        } else if(pj.at("geometry").is_obj()){
            Json v(Json::Object{}); v["id"]="default"; v["geometry"]=pj.at("geometry"); versionJsons.push_back(v);
        } else if(pj.at("size_versions_mm").is_arr()&&!pj.at("size_versions_mm").a().empty()){
            int idx=0; for(auto&szj:pj.at("size_versions_mm").a()){
                Json v(Json::Object{}); v["id"]="size-"+to_string(++idx);
                Json g(Json::Object{}); g["type"]="box"; g["size_mm"]=szj; v["geometry"]=g; versionJsons.push_back(v);
            }
        } else {
            throw runtime_error("INVALID: part '"+pt.id+"' has no geometry/versions/size_versions_mm");
        }
        for(size_t vi=0;vi<versionJsons.size();++vi){
            Json vj=versionJsons[vi];
            string vid=vj.at("id").s("v"+to_string(vi+1));
            Json gj=vj.at("geometry"); if(gj.is_null()) gj=vj; // allow version itself to be geometry
            Version ver; ver.shape=parse_shape(gj,pt.id+":"+vid); ver.shape.version_id=vid;
            if(vj.has("declared_capacity_ml"))ver.declared_capacity_ml=vj.at("declared_capacity_ml").n(-1.0);
            if(vj.has("declared_inner_size_mm")){ver.has_declared_inner=true;ver.declared_inner=read_size3(vj.at("declared_inner_size_mm"),"declared_inner_size_mm for "+pt.id+":"+vid);}
            ver.capacity_source=vj.at("capacity_source").s("");
            if(build_poses)ver.orientations=build_orientations(ver.shape,pj,pb.cfg,pb.limitations);
            ver.capacity_valid=validate_adjustable_version(pt,ver,ver.capacity_reason);
            if(pt.adjustable.present) pb.first_adjustable_phase=min(pb.first_adjustable_phase,pt.phase);
            pt.versions.push_back(move(ver));
        }
        if(pt.versions.empty()) throw runtime_error("INVALID: part '"+pt.id+"' has no versions");
        for(auto&v:pt.versions){
            if(!v.capacity_valid)continue;
            if(!v.orientations.empty())++pt.placeable_version_count;
            for(auto&o:v.orientations){
                ++pt.static_total_orientation_count;
                double vol=o.bboxW*o.bboxD*o.height;
                if(o.bboxW<=pb.boxL+1e-6&&o.bboxD<=pb.boxW+1e-6&&o.height<=pb.zmax+1e-6){
                    ++pt.static_fit_orientation_count;
                    pt.static_max_bbox_volume=max(pt.static_max_bbox_volume,vol);
                    if(pt.static_min_bbox_volume<=0||vol<pt.static_min_bbox_volume)pt.static_min_bbox_volume=vol;
                }
            }
        }
        pb.parts.push_back(move(pt));
    }
    // Part indices and keys are local to one input.  phase 0/1/2 are the only phases.
    for(auto&pt:pb.parts) if(pt.phase<0||pt.phase>2) throw runtime_error("INVALID: part "+pt.id+" has unsupported phase");
    // Explicitly report the large-side-face limitation for extruded polygons.
    size_t largeSideFaces=0;
    bool has_boxes=false;
    for(auto&pt:pb.parts) for(auto&v:pt.versions){
        has_boxes|=v.shape.kind==ShapeDef::Kind::Box;
        if(v.shape.kind==ShapeDef::Kind::PolygonExtrusion){
            for(auto&sf:v.shape.base_poly.outer){
                (void)sf;
            }
            auto sides=build_side_faces(v.shape.base_poly);
            for(auto&f:sides) if(len2(f.b-f.a)*v.shape.height>100.0+1e-9) ++largeSideFaces;
        }
    }
    if(largeSideFaces){ pb.limitations.push_back(to_string(largeSideFaces)+" polygonal-extrusion side faces have area >100 mm^2 but are not offered as down orientations in v1. This is an explicit unsupported orientation class, not a silent box approximation."); }
    if(raw.at("limitations").is_arr()) for(auto&x:raw.at("limitations").a()) if(x.is_str()) pb.limitations.push_back("INPUT: "+x.s());
    // Saved states can contain oblique boxes, and saved cursor/orientation
    // indices describe the old candidate order.
    const string box_policy=has_boxes ? "|axis-aligned-boxes-v1" : "";
    pb.full_hash=to_string(fnv1a64(json_dump(raw,0)+box_policy));
    pb.fixed_hash=to_string(fnv1a64(make_fixed_hash_json(raw,pb.input_version)+box_policy));
    return pb;
}

// ---------------------------------------------------------------------------
// Placements, contacts, canonical states
// ---------------------------------------------------------------------------
struct Placement {
    int type=-1, version=-1, orient=-1;
    int64_t x_um=0,y_um=0,z_um=0;
    bool operator==(const Placement&o)const{return type==o.type&&version==o.version&&orient==o.orient&&x_um==o.x_um&&y_um==o.y_um&&z_um==o.z_um;}
    bool operator<(const Placement&o)const{
        if(type!=o.type)return type<o.type; if(version!=o.version)return version<o.version; if(orient!=o.orient)return orient<o.orient;
        if(x_um!=o.x_um)return x_um<o.x_um; if(y_um!=o.y_um)return y_um<o.y_um; return z_um<o.z_um;
    }
};
static double um2mm(int64_t u){return (double)u/(double)UM_PER_MM;}
static int64_t mm2um(double mm){return (int64_t)llround(mm*(double)UM_PER_MM);}
static const OrientedShape& oriented_of(const Problem& pb,const Placement&p){return pb.parts[p.type].versions[p.version].orientations[p.orient];}
static Poly world_footprint(const OrientedShape&o,const Placement&p){
    const double x=um2mm(p.x_um),y=um2mm(p.y_um);
    if (o.footprint.curve) {
        auto profile=curve_geom::translate_profile(*o.footprint.curve,{x,y});
        return make_poly_from_curve(profile,g_curve_mesh_tolerance_mm);
    }
    Poly out;
    out.outer.reserve(o.footprint.outer.size()); for(auto&q:o.footprint.outer)out.outer.push_back({q.x+x,q.y+y});
    for(auto&h:o.footprint.holes){vector<Vec2> hh;hh.reserve(h.size());for(auto&q:h)hh.push_back({q.x+x,q.y+y});out.holes.push_back(move(hh));}
    return out;
}
static double oriented_volume(const OrientedShape&o){ return poly_area_abs(o.footprint)*o.height; }
static vector<Vec2> sample_inside_footprint(const Poly& p,int maxn=8){
    vector<Vec2> out;
    auto push_unique=[&](Vec2 q){for(auto&r:out)if(dist2(q,r)<1e-7)return;out.push_back(q);};
    // First try a 9x9 lattice over the bounding box; this is sampling of the face,
    // not a collision grid.  It is used only to obtain contact witnesses.
    double minx=1e300,miny=1e300,maxx=-1e300,maxy=-1e300;
    for(auto&q:p.outer){minx=min(minx,q.x);miny=min(miny,q.y);maxx=max(maxx,q.x);maxy=max(maxy,q.y);}
    for(int i=1;i<=7&&(int)out.size()<maxn;++i)for(int j=1;j<=7&&(int)out.size()<maxn;++j){
        Vec2 q(minx+(maxx-minx)*i/8.0,miny+(maxy-miny)*j/8.0);
        if(point_in_poly(q,p,1e-9)>0)push_unique(q);
    }
    if(out.empty())for(auto&q:p.outer)if(point_in_poly(q,p,1e-9)>=0){push_unique(q);break;}
    return out;
}
struct ContactEvent {
    string faceA,faceB;
    vector<Vec3> points;
};
struct ContactReport {
    vector<ContactEvent> events;
    int uniqueFaces=0;
    int uniquePoints=0;
    bool satisfied=false;
};
static void add_contact(vector<ContactEvent>& ev,const string&a,const string&b,vector<Vec3> pts){
    // Deduplicate points within this event.
    vector<Vec3> q;
    for(auto&p:pts){bool dup=false;for(auto&r:q)if(dist3(p,r)<=1e-5){dup=true;break;}if(!dup)q.push_back(p);}
    if(q.empty())return;
    ev.push_back({a,b,move(q)});
}
static vector<Vec2> collect_face_overlap_points(const Poly&A,const Poly&B,double tol){
    if (A.curve || B.curve)
        return curve_face_overlap_witnesses(A,B,tol);
    vector<Vec2> pts;
    auto add=[&](Vec2 q){for(auto&r:pts)if(dist2(q,r)<=tol*0.25+1e-6)return;pts.push_back(q);};
    for(auto&q:A.outer)if(point_in_poly(q,B,tol)>=0)add(q);
    for(auto&h:A.holes)for(auto&q:h)if(point_in_poly(q,B,tol)>=0)add(q);
    for(auto&q:B.outer)if(point_in_poly(q,A,tol)>=0)add(q);
    for(auto&h:B.holes)for(auto&q:h)if(point_in_poly(q,A,tol)>=0)add(q);
    auto ea=all_edges(A),eb=all_edges(B);
    for(auto&[a,b]:ea)for(auto&[c,d]:eb){Vec2 q;if(segments_touch(a,b,c,d,tol,&q))add(q);}
    if(pts.size()<2){
        auto s=sample_inside_footprint(A,16);
        for(auto&q:s)if(point_in_poly(q,B,tol)>=0)add(q);
    }
    if(pts.size()<2){
        auto s=sample_inside_footprint(B,16);
        for(auto&q:s)if(point_in_poly(q,A,tol)>=0)add(q);
    }
    return pts;
}
struct BoxWall {
    Vec2 inward; // normal of the game-box wall pointing into the usable interior
    Vec2 point;  // a point on the face line
    string id;
};
static vector<BoxWall> box_walls(const Problem& pb){
    return {
        {{1,0},{0,0},"box:x0"},{{-1,0},{pb.boxL,0},"box:xL"},
        {{0,1},{0,0},"box:y0"},{{0,-1},{0,pb.boxW},"box:yL"}
    };
}
static vector<Vec3> points_on_vertical_overlap(const Vec2&nA,const Vec2&segA0,const Vec2&segA1,const Vec2&segB0,const Vec2&segB1,double zA0,double zA1,double zB0,double zB1,const Vec2&posA,const Vec2&posB,double tol){
    Vec2 t=perp_left(nA); // any tangent
    double a0=dot2(segA0+posA,t),a1=dot2(segA1+posA,t); if(a0>a1)swap(a0,a1);
    double b0=dot2(segB0+posB,t),b1=dot2(segB1+posB,t); if(b0>b1)swap(b0,b1);
    double lo=max(a0,b0),hi=min(a1,b1); if(lo>hi+tol)return {};
    double zlo=max(zA0,zB0),zhi=min(zA1,zB1); if(zlo>zhi+tol)return {};
    vector<Vec3> out;
    // Recover a 3D point on A's line.  SegA0 world is a point on the line.
    Vec2 p0=segA0+posA;
    double base=dot2(p0,t);
    auto point_at=[&](double tang,double z){ Vec2 xy=p0+t*(tang-base); return Vec3{xy.x,xy.y,z}; };
    double tm=0.5*(lo+hi), zm=0.5*(zlo+zhi);
    out.push_back(point_at(tm,zm));
    if(hi-lo>max(tol*0.5,1e-4)){out.push_back(point_at(lo+1e-6,zm));out.push_back(point_at(hi-1e-6,zm));}
    if(zhi-zlo>max(tol*0.5,1e-4)){out.push_back(point_at(tm,zlo+1e-6));out.push_back(point_at(tm,zhi-1e-6));}
    return out;
}
static ContactReport evaluate_contacts(const Problem& pb,const Placement& p,const vector<Placement>& prior,const SearchConfig& cfg){
    ContactReport rep; const auto&o=oriented_of(pb,p);
    Poly PF=world_footprint(o,p);
    double pz0=um2mm(p.z_um),pz1=pz0+o.height;
    double tol=cfg.contact_tol_mm;
    Vec2 ppos{um2mm(p.x_um),um2mm(p.y_um)};
    // Game-box floor.
    if(fabs(pz0)<=tol){
        auto ins=sample_inside_footprint(PF,5);
        vector<Vec3> pts; for(auto&q:ins)pts.push_back({q.x,q.y,pz0});
        add_contact(rep.events,"part:"+to_string(p.type)+":f0","box:bottom",pts);
    }
    // Game-box side walls.
    for(auto&w:box_walls(pb)){
        for(size_t fi=0;fi<o.sides.size();++fi){
            const auto&sf=o.sides[fi];
            if(dot2(sf.normal,w.inward)>-0.9995)continue;
            // Target wall line expressed with the new face's normal.
            double target=dot2(sf.normal,w.point);
            double actual=sf.offset+dot2(sf.normal,ppos);
            if(fabs(actual-target)>tol)continue;
            Vec2 a=sf.a+ppos,b=sf.b+ppos;
            // Use a long interval for the wall and clamp candidate contact points to the wall extent.
            double zlo=max(pz0,0.0),zhi=min(pz1,pb.boxH); if(zlo>zhi+tol)continue;
            Vec2 t=perp_left(sf.normal);
            double u0=dot2(a,t),u1=dot2(b,t); if(u0>u1)swap(u0,u1);
            double umid=0.5*(u0+u1), zm=0.5*(zlo+zhi);
            Vec2 xy=a+t*(umid-dot2(a,t));
            if(xy.x>=-tol&&xy.x<=pb.boxL+tol&&xy.y>=-tol&&xy.y<=pb.boxW+tol){
                vector<Vec3> pts{{xy.x,xy.y,zm}};
                if(zhi-zlo>1e-4){pts.push_back({xy.x,xy.y,zlo+1e-6});pts.push_back({xy.x,xy.y,zhi-1e-6});}
                add_contact(rep.events,"part:"+to_string(p.type)+":f"+to_string(2+fi),w.id,pts);
            }
        }
    }
    // Existing parts.
    for(size_t qi=0;qi<prior.size();++qi){
        const auto&q=prior[qi]; const auto&qo=oriented_of(pb,q);
        Poly QF=world_footprint(qo,q);
        double qz0=um2mm(q.z_um),qz1=qz0+qo.height;
        Vec2 qpos{um2mm(q.x_um),um2mm(q.y_um)};
        double pgapx=max({ppos.x-(qpos.x+qo.bboxW),qpos.x-(ppos.x+o.bboxW),0.0});
        double pgapy=max({ppos.y-(qpos.y+qo.bboxD),qpos.y-(ppos.y+o.bboxD),0.0});
        double pgapz=max({pz0-qz1,qz0-pz1,0.0});
        if(max({pgapx,pgapy,pgapz})>tol)continue;
        string qp="part:"+to_string(q.type)+"@"+to_string(qi)+":f";
        string pp="part:"+to_string(p.type)+":f";
        // horizontal-horizontal pair: p bottom on q top
        if(fabs(pz0-qz1)<=tol){
            auto xy=collect_face_overlap_points(PF,QF,tol);
            vector<Vec3> pts; for(auto&r:xy)pts.push_back({r.x,r.y,pz0});
            add_contact(rep.events,pp+"0",qp+"1",pts);
        }
        // p top on q bottom
        if(fabs(pz1-qz0)<=tol){
            auto xy=collect_face_overlap_points(PF,QF,tol);
            vector<Vec3> pts; for(auto&r:xy)pts.push_back({r.x,r.y,pz1});
            add_contact(rep.events,pp+"1",qp+"0",pts);
        }
        // vertical-vertical faces, using opposite-normal angle buckets so big
        // photo contours do not require O(nP*nQ) face-pair scans.
        for(size_t fi=0;fi<o.sides.size();++fi){
            const auto&a=o.sides[fi];
            int target=(normal_bucket_index(a.normal)+NORMAL_BUCKETS/2)%NORMAL_BUCKETS;
            for(int off=-4;off<=4;++off){
                int key=(target+off+NORMAL_BUCKETS)%NORMAL_BUCKETS;
                auto itb=qo.side_normal_buckets.find(key);if(itb==qo.side_normal_buckets.end())continue;
                for(size_t gi:itb->second){
                    const auto&b=qo.sides[gi];
                    if(dot2(a.normal,b.normal)>-0.9995)continue;
                    double planeA=a.offset+dot2(a.normal,ppos);
                    Vec2 targetPoint=b.a+qpos;
                    double planeBTarget=dot2(a.normal,targetPoint);
                    if(fabs(planeA-planeBTarget)>tol)continue;
                    auto pts=points_on_vertical_overlap(a.normal,a.a,a.b,b.a,b.b,pz0,pz1,qz0,qz1,ppos,qpos,tol);
                    add_contact(rep.events,pp+to_string(2+fi),qp+to_string(2+gi),pts);
                }
            }
        }
        // p vertical side vs q horizontal faces
        for(size_t fi=0;fi<o.sides.size();++fi){
            const auto&sf=o.sides[fi]; Vec2 a=sf.a+ppos,b=sf.b+ppos;
            for(int side=0;side<2;++side){
                double hz=side?qz1:qz0; if(hz<pz0-tol||hz>pz1+tol)continue;
                // segment-vs-footprint closure
                vector<Vec2> hits=line_poly_contact_points(a,b,QF,tol);
                vector<Vec3> pts; for(auto&r:hits)pts.push_back({r.x,r.y,hz});
                add_contact(rep.events,pp+to_string(2+fi),qp+to_string(side?1:0),pts);
            }
        }
        // p horizontal faces vs q vertical sides
        for(size_t gi=0;gi<qo.sides.size();++gi){
            const auto&sf=qo.sides[gi]; Vec2 a=sf.a+qpos,b=sf.b+qpos;
            for(int side=0;side<2;++side){
                double hz=side?pz1:pz0; if(hz<qz0-tol||hz>qz1+tol)continue;
                vector<Vec2> hits=line_poly_contact_points(a,b,PF,tol);
                vector<Vec3> pts; for(auto&r:hits)pts.push_back({r.x,r.y,hz});
                add_contact(rep.events,pp+to_string(side?1:0),qp+to_string(2+gi),pts);
            }
        }
    }
    // Only the external/target face counts toward the "two different boundary
    // faces" rule.  The new part's own face is not a second environmental face.
    set<string> faces;
    for(auto&e:rep.events){faces.insert(e.faceB);}
    rep.uniqueFaces=(int)faces.size();
    vector<Vec3> distinct;
    double pe=cfg.point_distinct_eps_mm;
    for(auto&e:rep.events)for(auto&p:e.points){bool dup=false;for(auto&q:distinct)if(dist3(p,q)<=pe){dup=true;break;}if(!dup)distinct.push_back(p);}
    rep.uniquePoints=(int)distinct.size();
    rep.satisfied=rep.uniqueFaces>=2&&rep.uniquePoints>=2;
    return rep;
}
static bool placements_collide(const Problem& pb,const Placement&a,const Placement&b,double eps){
    const auto&oa=oriented_of(pb,a); const auto&ob=oriented_of(pb,b);
    double ax=um2mm(a.x_um),ay=um2mm(a.y_um),az0=um2mm(a.z_um),az1=az0+oa.height;
    double bx=um2mm(b.x_um),by=um2mm(b.y_um),bz0=um2mm(b.z_um),bz1=bz0+ob.height;
    if(ax+oa.bboxW<=bx+1e-9||bx+ob.bboxW<=ax+1e-9||ay+oa.bboxD<=by+1e-9||by+ob.bboxD<=ay+1e-9)return false;
    double ov=min(az1,bz1)-max(az0,bz0);
    if(ov<=eps)return false;
    Poly A=world_footprint(oa,a),B=world_footprint(ob,b);
    return footprint_overlap_positive(A,B,1e-7);
}
static bool placement_in_bounds(const Problem& pb,const Placement&p,double tol){
    const auto&o=oriented_of(pb,p);
    double x0=um2mm(p.x_um),y0=um2mm(p.y_um),z0=um2mm(p.z_um);
    if(x0<-tol||y0<-tol||z0<-tol)return false;
    if(x0+o.bboxW>pb.boxL+tol||y0+o.bboxD>pb.boxW+tol||z0+o.height>pb.zmax+tol)return false;
    return true;
}
static bool height_allowed(const Problem& pb,double top_z){ return top_z<=pb.zmax+1e-9; }

// State is a canonical graph node.  Placements are sorted for the key; witness keeps
// one valid insertion order so final contact validation does not have to guess an order.
struct State {
    vector<Placement> placements;
    vector<Placement> witness;
    vector<int> remaining;
    int phase=0;
    string key;
    uint64_t hash=0;
    double max_top=0;
    double placed_volume=0;
    double score=0;
};
static string pack_i64(int64_t v){ string s(8,'\0'); uint64_t u=(uint64_t)v; for(int i=0;i<8;++i)s[i]=(char)((u>>(8*i))&0xff); return s; }
static string pack_i32(int32_t v){ string s(4,'\0'); uint32_t u=(uint32_t)v; for(int i=0;i<4;++i)s[i]=(char)((u>>(8*i))&0xff); return s; }
static void update_state_cache(const Problem& pb,State&s){
    s.max_top=0; s.placed_volume=0;
    for(auto&p:s.placements){const auto&o=oriented_of(pb,p);s.max_top=max(s.max_top,um2mm(p.z_um)+o.height);s.placed_volume+=oriented_volume(o);}
    // Prefer low top, then more placed volume; phase progress comes first.
    s.score=(double)s.phase*1e9 - s.max_top*1e3 + s.placed_volume*1e-3 + (double)s.placements.size()*1e-6;
}
static void rebuild_state_key(const Problem& pb,State&s){
    // Sort placements into canonical geometry order.  The witness is intentionally not sorted.
    sort(s.placements.begin(),s.placements.end());
    string k;
    for(auto&p:s.placements){
        k += "T"+to_string(p.type)+"V"+to_string(p.version)+"O"+to_string(p.orient);
        k += pack_i64(p.x_um);k+=pack_i64(p.y_um);k+=pack_i64(p.z_um);
    }
    k += "|R";
    for(int r:s.remaining)k+=to_string(r)+",";
    k += "|P"+to_string(s.phase);
    s.key=move(k); s.hash=fnv1a64(s.key);
    int ph=s.phase; while(ph<3){bool any=false;for(size_t i=0;i<pb.parts.size();++i)if(pb.parts[i].phase==ph&&s.remaining[i]>0){any=true;break;}if(any)break;++ph;}
    if(ph!=s.phase){s.phase=ph; // If phase advanced, include it in the key too.
        s.key += "A"+to_string(s.phase); s.hash=fnv1a64(s.key);
    }
    update_state_cache(pb,s);
}
static State make_start_state(const Problem& pb){
    State s; s.remaining.resize(pb.parts.size()); for(size_t i=0;i<pb.parts.size();++i)s.remaining[i]=pb.parts[i].quantity;
    s.phase=3; for(int ph=0;ph<3;++ph){for(size_t i=0;i<pb.parts.size();++i)if(pb.parts[i].phase==ph&&s.remaining[i]>0){s.phase=ph;goto done;}} done:
    rebuild_state_key(pb,s); return s;
}
static State make_child_state(const Problem& pb,const State&parent,const Placement&p){
    State s; s.placements=parent.placements; s.placements.push_back(p);
    s.witness=parent.witness; s.witness.push_back(p);
    s.remaining=parent.remaining;
    if(p.type<0||p.type>=(int)s.remaining.size()||s.remaining[p.type]<=0) throw runtime_error("INTERNAL: invalid child part type");
    --s.remaining[p.type];
    int ph=parent.phase;
    while(ph<3){bool any=false;for(size_t i=0;i<pb.parts.size();++i)if(pb.parts[i].phase==ph&&s.remaining[i]>0){any=true;break;}if(any)break;++ph;}
    s.phase=ph;
    rebuild_state_key(pb,s);
    return s;
}
static bool state_complete(const State&s){return s.phase>=3;}

// ---------------------------------------------------------------------------
// Budget, statistics, candidate generation
// ---------------------------------------------------------------------------
static chrono::steady_clock::time_point search_deadline_after(
        chrono::steady_clock::time_point start,double seconds) {
    using Clock=chrono::steady_clock;
    if (!isfinite(seconds) || seconds<0)
        throw runtime_error("INVALID: time budget must be finite and nonnegative (0 is unlimited)");
    if (seconds==0) return Clock::time_point::max();
    const auto max_seconds=chrono::duration<double>(Clock::time_point::max().time_since_epoch()).count()
        -chrono::duration<double>(start.time_since_epoch()).count();
    if (seconds>=max_seconds)
        throw runtime_error("INVALID: time budget exceeds the clock range");
    return start+chrono::duration_cast<Clock::duration>(chrono::duration<double>(seconds));
}

struct SearchBudget {
    chrono::steady_clock::time_point start;
    chrono::steady_clock::time_point deadline;
    atomic<bool> canceled{false};
    atomic<size_t> expansion_slots{0};
    size_t max_expansions=0;
    SearchBudget(double seconds,size_t maxexp):start(chrono::steady_clock::now()),deadline(search_deadline_after(start,seconds)),max_expansions(maxexp){}
    bool time_expired()const{return chrono::steady_clock::now()>=deadline;}
    bool expired()const{return canceled.load(memory_order_relaxed)||time_expired();}
    bool acquire_expansion_slot(){
        size_t n=expansion_slots.fetch_add(1,memory_order_relaxed);
        if(max_expansions>0&&n>=max_expansions){canceled.store(true,memory_order_relaxed);return false;}
        return true;
    }
    double elapsed()const{return chrono::duration<double>(chrono::steady_clock::now()-start).count();}
};
struct DeadEndGroupInfo {
    int version=-1,orient=-1;
    size_t attempts=0,accepted=0;
    size_t z_exact_generated=0,z_sample_generated=0,xy_generated=0;
    size_t bounds_rejects=0,height_rejects=0,collision_rejects=0,contact_rejects=0;
    bool initialized=false,exhausted=false,plan_empty=false,no_accept=false;
    bool truncated=false,budget_uncovered=false;
};
struct DeadEndTypeInfo {
    string type_id;
    int remaining=0;
    size_t static_fit_orientation_count=0;
    size_t placeable_version_count=0;
    size_t attempts=0,accepted=0;
    // Per-type expensive-test outcomes.  They let a saved failure distinguish
    // "all tested candidates were rejected" from "the group was not covered".
    size_t generated_candidates=0,bounds_rejects=0,height_rejects=0,collision_rejects=0,contact_rejects=0;
    size_t groups=0,groups_attempted=0,groups_exhausted=0,groups_no_accept=0,groups_budget_uncovered=0,groups_plan_empty=0;
    bool probed=false,static_unfit=false,canceled=false,truncated=false,target_reached=false,all_exhausted=false;
    vector<DeadEndGroupInfo> group_details;
};
struct DeadEndRecord {
    size_t depth=0;
    int phase=0;
    string state_key_b64;
    vector<string> placements;
    vector<DeadEndTypeInfo> remaining_types;
    string reason;
};
struct LayerRunStat {
    size_t layer_index=0;
    int parent_depth=0;
    int phase=0;
    size_t parents=0;
    size_t children_generated=0;
    size_t pending_parents=0;
    size_t open_children=0;
    size_t expanded_nodes_delta=0;
    size_t beam_input=0;
    size_t beam_kept=0;
    size_t beam_discards=0;
    bool layer_completed=false;
    double start_elapsed_sec=0;
    double wall_sec=0;
};
struct Stats {
    atomic<size_t> nodesExpanded{0};
    atomic<size_t> expansionCalls{0};
    atomic<size_t> uniqueStates{0};
    atomic<size_t> duplicateHits{0};
    atomic<size_t> collisionRejects{0};
    atomic<size_t> contactRejects{0};
    atomic<size_t> boundsRejects{0};
    atomic<size_t> heightRejects{0};
    atomic<size_t> candidateAttempts{0};
    atomic<size_t> candidatesAccepted{0};
    atomic<size_t> candidateTruncations{0};
    atomic<size_t> beamDiscards{0};
    atomic<size_t> probeAttempts{0};
    atomic<size_t> probeAccepted{0};
    atomic<size_t> probeGenerationCalls{0};
    atomic<size_t> fullGenerationCalls{0};
    atomic<size_t> generatedChildren{0};
    atomic<size_t> probeShortlistCalls{0};
    atomic<size_t> probeTypesSkippedByShortlist{0};
    atomic<size_t> probeTypesStaticUnfit{0};
    atomic<size_t> reusedProbeAttempts{0};
    atomic<size_t> reusedProbeCandidates{0};
    atomic<size_t> continuationAttempts{0};
    atomic<size_t> continuationAccepted{0};
    atomic<size_t> typeBranchesSelected{0};
    atomic<size_t> solutionCandidates{0};
    atomic<size_t> solutionVerificationFailures{0};
    atomic<size_t> peakFrontier{0};
    atomic<size_t> peakMemoryBytes{0};
    atomic<size_t> canceledExpansions{0};
    atomic<size_t> coverageIncompleteFailures{0};
    // Detailed diagnostics (guarded because worker threads can update them).
    mutable mutex detailMutex;
    map<size_t,size_t> expandedByDepth;
    map<size_t,size_t> expandedByPhase;
    map<int,size_t> expandedByType;
    map<int,size_t> truncationsByType;
    map<int,size_t> probeTruncationsByType;
    map<int,size_t> attemptsByType;
    map<int,size_t> acceptedByType;
    map<string,size_t> orientationAttempts;
    map<string,size_t> orientationAccepted;
    map<string,size_t> orientationTruncations;
    map<string,size_t> orientationBudgetUncovered;
    map<string,size_t> orientationExhaustedNoAccept;
    map<string,size_t> xySourceAttempts;
    map<string,size_t> xySourceGenerated;
    map<string,size_t> xySourceTruncated;
    vector<DeadEndRecord> deadEnds;
    vector<LayerRunStat> layerStats;
    atomic<size_t> contactFastCalls{0};
    atomic<size_t> contactFastEarlySuccess{0};
    atomic<size_t> contactFastFallbacks{0};
    atomic<size_t> zExactAttempts{0};
    atomic<size_t> zSampleAttempts{0};
    atomic<size_t> zExactGenerated{0};
    atomic<size_t> zSampleGenerated{0};
    atomic<size_t> maxPlacedCount{0};
    atomic<uint64_t> candidateGenNs{0};
    atomic<uint64_t> probeGenNs{0};
    atomic<uint64_t> continuationGenNs{0};
    atomic<uint64_t> collisionNs{0};
    atomic<uint64_t> contactNs{0};
    atomic<uint64_t> stateKeyNs{0};
    atomic<uint64_t> dedupNs{0};
    atomic<uint64_t> beamSelectionNs{0};
    atomic<uint64_t> checkpointIoNs{0};
    void bumpMaxPlaced(size_t d){size_t p=maxPlacedCount.load(memory_order_relaxed);while(d>p&&!maxPlacedCount.compare_exchange_weak(p,d,memory_order_relaxed)){}}
    void recordExpansion(size_t depth,int phase,int type){
        bumpMaxPlaced(depth);
        lock_guard<mutex> lk(detailMutex);
        ++expandedByDepth[depth];++expandedByPhase[(size_t)phase];++expandedByType[type];
    }
    void recordGeneration(int type,int attempts,int accepted,bool probe,bool truncated){
        lock_guard<mutex> lk(detailMutex);
        attemptsByType[type]+=attempts;acceptedByType[type]+=accepted;
        if(truncated) (probe?probeTruncationsByType:truncationsByType)[type]++;
    }
    void recordOrientationGroup(int type,int version,int orient,int attempts,int accepted,bool truncated){
        string key=to_string(type)+"|"+to_string(version)+"|"+to_string(orient);
        lock_guard<mutex> lk(detailMutex);
        orientationAttempts[key]+=attempts;orientationAccepted[key]+=accepted;
        if(truncated)orientationTruncations[key]++;
    }
    void recordDeadEnd(DeadEndRecord rec){
        lock_guard<mutex> lk(detailMutex);
        for(auto&r:deadEnds)if(r.state_key_b64==rec.state_key_b64)return;
        deadEnds.push_back(move(rec));
        sort(deadEnds.begin(),deadEnds.end(),[](const DeadEndRecord&a,const DeadEndRecord&b){if(a.depth!=b.depth)return a.depth>b.depth;return a.state_key_b64<b.state_key_b64;});
        if(deadEnds.size()>32)deadEnds.resize(32);
    }
    void recordLayerStat(const LayerRunStat&st){
        lock_guard<mutex> lk(detailMutex);
        if(layerStats.size()>=4096)return;
        layerStats.push_back(st);
    }
};
struct ScopedNsTimer {
    atomic<uint64_t>& dst;
    chrono::steady_clock::time_point start;
    explicit ScopedNsTimer(atomic<uint64_t>&d):dst(d),start(chrono::steady_clock::now()){}
    ~ScopedNsTimer(){dst.fetch_add((uint64_t)chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now()-start).count(),memory_order_relaxed);}
};
struct GenCounters {
    size_t attempts=0, boundsRejects=0, heightRejects=0, collisionRejects=0, contactRejects=0;
    size_t accepted=0, duplicatesSkipped=0;
    bool truncated=false, canceled=false;
};
enum class XYSource : uint8_t { Corner=0, Exact=1, AlignedGrid=2, SampleGrid=3 };
static const char* xy_source_name(int s){
    switch(s){case 0:return "corner";case 1:return "exact_alignment";case 2:return "aligned_grid";default:return "sample_grid";}
}
struct XYPoint { double x=0,y=0; uint8_t source=0; };
struct XYSet {
    vector<XYPoint> points;
    array<size_t,4> generated{};
    array<size_t,4> truncated{};
    bool overallTruncated=false;
};
struct ZCandidate { double z=0; bool exactContact=false; };

// Conservative whole-state XY AABB grid for collision broad phase.
struct CollisionAabbGrid {
    double cell=16.0;
    int nx=1,ny=1;
    vector<vector<int>> cells;
    vector<int> stamp;
    vector<Poly> priorWorld;
    vector<vector<pair<Vec2,Vec2>>> priorEdges;
    vector<array<double,4>> priorBounds; // world x0,y0,x1,y1
    vector<double> priorZ0,priorZ1;
    int queryStamp=0;
    void build(const Problem&pb,const State&state){
        nx=max(1,(int)ceil(pb.boxL/cell)+1);
        ny=max(1,(int)ceil(pb.boxW/cell)+1);
        cells.assign((size_t)nx*ny,{});
        stamp.assign(state.placements.size(),-1);
        priorWorld.resize(state.placements.size());
        priorEdges.resize(state.placements.size());
        priorBounds.resize(state.placements.size());
        priorZ0.resize(state.placements.size());
        priorZ1.resize(state.placements.size());
        for(size_t i=0;i<state.placements.size();++i){
            const auto&q=state.placements[i];const auto&qo=oriented_of(pb,q);
            priorWorld[i]=world_footprint(qo,q);
            priorEdges[i]=all_edges(priorWorld[i]);
            priorZ0[i]=um2mm(q.z_um);priorZ1[i]=priorZ0[i]+qo.height;
            double x0=um2mm(q.x_um),y0=um2mm(q.y_um),x1=x0+qo.bboxW,y1=y0+qo.bboxD;
            priorBounds[i]={x0,y0,x1,y1};
            int ix0=max(0,min(nx-1,(int)floor(x0/cell))),ix1=max(0,min(nx-1,(int)floor(x1/cell)));
            int iy0=max(0,min(ny-1,(int)floor(y0/cell))),iy1=max(0,min(ny-1,(int)floor(y1/cell)));
            for(int ix=ix0;ix<=ix1;++ix)for(int iy=iy0;iy<=iy1;++iy)cells[(size_t)ix*ny+iy].push_back((int)i);
        }
    }
    void query(double x0,double y0,double x1,double y1,vector<int>&out){
        out.clear();++queryStamp;
        int ix0=max(0,min(nx-1,(int)floor(x0/cell))),ix1=max(0,min(nx-1,(int)floor(x1/cell)));
        int iy0=max(0,min(ny-1,(int)floor(y0/cell))),iy1=max(0,min(ny-1,(int)floor(y1/cell)));
        for(int ix=ix0;ix<=ix1;++ix)for(int iy=iy0;iy<=iy1;++iy){
            for(int qi:cells[(size_t)ix*ny+iy])if(stamp[(size_t)qi]!=queryStamp){stamp[(size_t)qi]=queryStamp;out.push_back(qi);}
        }
    }
};
static bool candidate_collides_cached(const OrientedShape&o,double z0,const Poly& candidateFootprint,const CollisionAabbGrid&ctx,int qi,double eps){
    const auto&qpoly=ctx.priorWorld[(size_t)qi];
    double qz0=ctx.priorZ0[(size_t)qi],qz1=ctx.priorZ1[(size_t)qi];
    double ov=min(z0+o.height,qz1)-max(z0,qz0);
    if(ov<=eps)return false;
    return footprint_overlap_positive(candidateFootprint,qpoly,1e-7);
}

// ---------------------------------------------------------------------------
// Contact fast path
// ---------------------------------------------------------------------------
// The slow reference evaluate_contacts() above remains the source of truth for
// final solution verification and diagnostics.  Search uses this path, which
// caches per-state prior footprints/edges and returns as soon as a valid proof
// (two distinct target faces plus two distinct points) has been accumulated.
// It mirrors evaluate_contacts()'s event generation and tolerances; tests must
// show zero satisfied/false differences against the reference corpus.
struct ContactFastResult {
    bool satisfied=false;
    bool usedFallback=false;
    size_t eventsConsidered=0;
    size_t pointsExamined=0;
};

static vector<Vec2> collect_face_overlap_points_cached(const Poly&A,const Poly&B,
        const vector<pair<Vec2,Vec2>>&ea,const vector<pair<Vec2,Vec2>>&eb,double tol){
    if (A.curve || B.curve)
        return curve_face_overlap_witnesses(A,B,tol);
    vector<Vec2> pts;
    auto add=[&](Vec2 q){for(auto&r:pts)if(dist2(q,r)<=tol*0.25+1e-6)return;pts.push_back(q);};
    for(auto&q:A.outer)if(point_in_poly(q,B,tol)>=0)add(q);
    for(auto&h:A.holes)for(auto&q:h)if(point_in_poly(q,B,tol)>=0)add(q);
    for(auto&q:B.outer)if(point_in_poly(q,A,tol)>=0)add(q);
    for(auto&h:B.holes)for(auto&q:h)if(point_in_poly(q,A,tol)>=0)add(q);
    for(auto&[a,b]:ea)for(auto&[c,d]:eb){Vec2 q;if(segments_touch(a,b,c,d,tol,&q))add(q);}
    if(pts.size()<2){
        auto s=sample_inside_footprint(A,16);
        for(auto&q:s)if(point_in_poly(q,B,tol)>=0)add(q);
    }
    if(pts.size()<2){
        auto s=sample_inside_footprint(B,16);
        for(auto&q:s)if(point_in_poly(q,A,tol)>=0)add(q);
    }
    return pts;
}

struct ContactProofAccumulator {
    double point_distinct_eps=1e-3;
    size_t events=0;
    size_t points_examined=0;
    bool has_first=false,has_second=false;
    uint64_t first_face=0,second_face=0;
    vector<Vec3> points;
    explicit ContactProofAccumulator(double pe):point_distinct_eps(pe){}
    // Returns true exactly when the contact rule is already proven.
    bool add(uint64_t target_face,const vector<Vec3>&raw_points){
        // Same intra-event dedup threshold as add_contact() in the reference.
        vector<Vec3> q;
        for(auto&p:raw_points){
            bool dup=false;
            for(auto&r:q)if(dist3(p,r)<=1e-5){dup=true;break;}
            if(!dup)q.push_back(p);
        }
        if(q.empty())return false;
        ++events;
        if(!has_first){has_first=true;first_face=target_face;}
        else if(target_face!=first_face&&!has_second){has_second=true;second_face=target_face;}
        for(auto&p:q){
            ++points_examined;
            bool dup=false;
            for(auto&r:points)if(dist3(p,r)<=point_distinct_eps){dup=true;break;}
            if(!dup){
                points.push_back(p);
                if(points.size()>=2)break;
            }
        }
        return has_first&&has_second&&points.size()>=2;
    }
    bool satisfied()const{return has_first&&has_second&&points.size()>=2;}
};

static bool evaluate_contacts_fast(const Problem&pb,const Placement&p,const vector<Placement>&prior,
        const SearchConfig&cfg,const CollisionAabbGrid* cache,ContactFastResult* out=nullptr){
    ContactFastResult result;
    if(out)*out=result;
    if(!cache||cache->priorWorld.size()!=prior.size()||cache->priorEdges.size()!=prior.size()||
       cache->priorBounds.size()!=prior.size()||cache->priorZ0.size()!=prior.size()||cache->priorZ1.size()!=prior.size()){
        result.usedFallback=true;
        result.satisfied=evaluate_contacts(pb,p,prior,cfg).satisfied;
        if(out)*out=result;
        return result.satisfied;
    }
    const auto&o=oriented_of(pb,p);
    Poly PF=world_footprint(o,p);
    vector<pair<Vec2,Vec2>> pfEdges;
    bool pfEdgesReady=false;
    auto pf_edges=[&]()->const vector<pair<Vec2,Vec2>>&{
        if(!pfEdgesReady){pfEdges=all_edges(PF);pfEdgesReady=true;}
        return pfEdges;
    };
    const double pz0=um2mm(p.z_um),pz1=pz0+o.height;
    const double tol=cfg.contact_tol_mm;
    const Vec2 ppos{um2mm(p.x_um),um2mm(p.y_um)};
    ContactProofAccumulator acc(cfg.point_distinct_eps_mm);
    auto process=[&](uint64_t face,const vector<Vec3>&pts)->bool{
        bool ok=acc.add(face,pts);
        if(ok){result.satisfied=true;result.eventsConsidered=acc.events;result.pointsExamined=acc.points_examined;if(out)*out=result;}
        return ok;
    };
    // Game-box floor.  The box top is intentionally not a contact target.
    if(fabs(pz0)<=tol){
        auto ins=sample_inside_footprint(PF,5);
        vector<Vec3> pts;for(auto&q:ins)pts.push_back({q.x,q.y,pz0});
        if(process(0,pts))return true;
    }
    // Game-box side walls, same wall order/ids and finite wall extent as the reference.
    auto walls=box_walls(pb);
    for(size_t wi=0;wi<walls.size();++wi){
        const auto&w=walls[wi];
        for(size_t fi=0;fi<o.sides.size();++fi){
            const auto&sf=o.sides[fi];
            if(dot2(sf.normal,w.inward)>-0.9995)continue;
            double target=dot2(sf.normal,w.point);
            double actual=sf.offset+dot2(sf.normal,ppos);
            if(fabs(actual-target)>tol)continue;
            Vec2 a=sf.a+ppos,b=sf.b+ppos;
            double zlo=max(pz0,0.0),zhi=min(pz1,pb.boxH);
            if(zlo>zhi+tol)continue;
            Vec2 t=perp_left(sf.normal);
            double u0=dot2(a,t),u1=dot2(b,t);if(u0>u1)swap(u0,u1);
            double umid=0.5*(u0+u1),zm=0.5*(zlo+zhi);
            Vec2 xy=a+t*(umid-dot2(a,t));
            if(xy.x>=-tol&&xy.x<=pb.boxL+tol&&xy.y>=-tol&&xy.y<=pb.boxW+tol){
                vector<Vec3> pts{{xy.x,xy.y,zm}};
                if(zhi-zlo>1e-4){pts.push_back({xy.x,xy.y,zlo+1e-6});pts.push_back({xy.x,xy.y,zhi-1e-6});}
                if(process(1+wi,pts))return true;
            }
        }
    }
    // Existing parts.  QF and QF edges are cached; the AABB gap rejection is
    // performed before touching the cached footprint.
    for(size_t qi=0;qi<prior.size();++qi){
        const auto&q=prior[qi];const auto&qo=oriented_of(pb,q);
        const auto&qb=cache->priorBounds[qi];
        const auto&QF=cache->priorWorld[qi];
        const auto&qe=cache->priorEdges[qi];
        const double qz0=cache->priorZ0[qi],qz1=cache->priorZ1[qi];
        const Vec2 qpos{um2mm(q.x_um),um2mm(q.y_um)};
        double pgapx=max({ppos.x-qb[2],qb[0]-(ppos.x+o.bboxW),0.0});
        double pgapy=max({ppos.y-qb[3],qb[1]-(ppos.y+o.bboxD),0.0});
        double pgapz=max({pz0-qz1,qz0-pz1,0.0});
        // contact_tol expansion is essential: touching/edge/point contacts and
        // candidates within tolerance must not be pruned by a strict overlap test.
        if(max({pgapx,pgapy,pgapz})>tol)continue;
        auto prior_face=[&](size_t face_index)->uint64_t{
            return (uint64_t(qi+1)<<32)|(uint32_t)face_index;
        };
        // Horizontal-horizontal: p bottom on q top.
        if(fabs(pz0-qz1)<=tol){
            auto xy=collect_face_overlap_points_cached(PF,QF,pf_edges(),qe,tol);
            vector<Vec3> pts;for(auto&r:xy)pts.push_back({r.x,r.y,pz0});
            if(process(prior_face(1),pts))return true;
        }
        // Horizontal-horizontal: p top on q bottom.
        if(fabs(pz1-qz0)<=tol){
            auto xy=collect_face_overlap_points_cached(PF,QF,pf_edges(),qe,tol);
            vector<Vec3> pts;for(auto&r:xy)pts.push_back({r.x,r.y,pz1});
            if(process(prior_face(0),pts))return true;
        }
        // Vertical-vertical faces, using the same opposite-normal bucket search.
        for(size_t fi=0;fi<o.sides.size();++fi){
            const auto&a=o.sides[fi];
            int target=(normal_bucket_index(a.normal)+NORMAL_BUCKETS/2)%NORMAL_BUCKETS;
            for(int off=-4;off<=4;++off){
                int key=(target+off+NORMAL_BUCKETS)%NORMAL_BUCKETS;
                auto itb=qo.side_normal_buckets.find(key);if(itb==qo.side_normal_buckets.end())continue;
                for(size_t gi:itb->second){
                    const auto&b=qo.sides[gi];
                    if(dot2(a.normal,b.normal)>-0.9995)continue;
                    double planeA=a.offset+dot2(a.normal,ppos);
                    Vec2 targetPoint=b.a+qpos;
                    double planeBTarget=dot2(a.normal,targetPoint);
                    if(fabs(planeA-planeBTarget)>tol)continue;
                    auto pts=points_on_vertical_overlap(a.normal,a.a,a.b,b.a,b.b,pz0,pz1,qz0,qz1,ppos,qpos,tol);
                    if(process(prior_face((size_t)(2+gi)),pts))return true;
                }
            }
        }
        // p vertical side vs q horizontal faces.
        for(size_t fi=0;fi<o.sides.size();++fi){
            const auto&sf=o.sides[fi];Vec2 a=sf.a+ppos,b=sf.b+ppos;
            for(int side=0;side<2;++side){
                double hz=side?qz1:qz0;if(hz<pz0-tol||hz>pz1+tol)continue;
                vector<Vec2> hits;
                for(auto&e:qe){Vec2 ip;if(segments_touch(a,b,e.first,e.second,tol,&ip))hits.push_back(ip);}
                if(hits.empty()){
                    int s0=point_in_poly(a,QF,tol),s1=point_in_poly(b,QF,tol);
                    if(s0>=0)hits.push_back(a);else if(s1>=0)hits.push_back(b);
                }
                vector<Vec3> pts;for(auto&r:hits)pts.push_back({r.x,r.y,hz});
                if(process(prior_face((size_t)(side?1:0)),pts))return true;
            }
        }
        // p horizontal faces vs q vertical sides.
        for(size_t gi=0;gi<qo.sides.size();++gi){
            const auto&sf=qo.sides[gi];Vec2 a=sf.a+qpos,b=sf.b+qpos;
            for(int side=0;side<2;++side){
                double hz=side?pz1:pz0;if(hz<qz0-tol||hz>qz1+tol)continue;
                vector<Vec2> hits;
                for(auto&e:pf_edges()){Vec2 ip;if(segments_touch(a,b,e.first,e.second,tol,&ip))hits.push_back(ip);}
                if(hits.empty()){
                    int s0=point_in_poly(a,PF,tol),s1=point_in_poly(b,PF,tol);
                    if(s0>=0)hits.push_back(a);else if(s1>=0)hits.push_back(b);
                }
                vector<Vec3> pts;for(auto&r:hits)pts.push_back({r.x,r.y,hz});
                if(process(prior_face((size_t)(2+gi)),pts))return true;
            }
        }
    }
    result.satisfied=acc.satisfied();
    result.eventsConsidered=acc.events;
    result.pointsExamined=acc.points_examined;
    if(out)*out=result;
    return result.satisfied;
}
struct CandidateGroup {
    int vi=-1,oi=-1;
    bool initialized=false,exhausted=false,planEmpty=false,noAccept=false;
    bool truncated=false,budgetUncovered=false;
    bool reportedTruncated=false,reportedBudgetUncovered=false,reportedNoAccept=false;
    vector<ZCandidate> zExact,zSample;
    vector<XYPoint> xys;
    // Exact and sampled Z use independent cursors.  They are interleaved one
    // expensive attempt at a time, and neither queue is discarded when the
    // other is scheduled.  A group is exhausted only when both retained
    // queues have no remaining (Z,XY) pair.
    size_t exactZIndex=0,sampleZIndex=0;
    size_t exactXYIndex=0,sampleXYIndex=0;
    bool preferExact=true;
    size_t attempts=0,accepted=0;
    size_t boundsRejects=0,heightRejects=0,collisionRejects=0,contactRejects=0;
    size_t reportedAttempts=0,reportedAccepted=0;
};
struct CandidateGenerationContext {
    int type=-1;
    vector<CandidateGroup> groups;
    unordered_set<string> tried;
    vector<Placement> candidates;
    GenCounters cnt;
    CollisionAabbGrid collisionGrid;
    uint64_t collisionNs=0,contactNs=0;
    size_t reportedAttempts=0,reportedAccepted=0,reportedBounds=0,reportedHeight=0,reportedCollision=0,reportedContact=0;
    uint64_t reportedCollisionNs=0,reportedContactNs=0;
    array<size_t,4> xyAttempts{};
    array<size_t,4> xyGenerated{};
    array<size_t,4> xyTruncated{};
    array<size_t,4> reportedXYAttempts{};
    array<size_t,4> reportedXYGenerated{};
    array<size_t,4> reportedXYTruncated{};
    size_t zExactAttempts=0,zSampleAttempts=0,zExactGenerated=0,zSampleGenerated=0;
    size_t reportedZExactAttempts=0,reportedZSampleAttempts=0,reportedZExactGenerated=0,reportedZSampleGenerated=0;
    size_t fastContactCalls=0,fastContactEarlySuccess=0,fastContactFallbacks=0;
    size_t reportedFastContactCalls=0,reportedFastContactEarlySuccess=0,reportedFastContactFallbacks=0;
    // Historical coverage flags are set with |= and never gate a later call.
    // lastCallBudgetExhausted describes only the current advance_context call.
    bool truncated=false,canceled=false,budgetExhausted=false,allExhausted=false,targetReached=false;
    bool lastCallBudgetExhausted=false;
};
struct GenResult {
    vector<Placement> candidates;
    GenCounters cnt;
    shared_ptr<CandidateGenerationContext> context;
};

static vector<ZCandidate> make_z_candidates(const Problem& pb,const State&state,double newHeight,const SearchConfig&cfg,const SearchBudget&budget,GenCounters&cnt){
    vector<ZCandidate> vals;unordered_set<int64_t> seen;
    auto add=[&](double mm,bool exact){
        if(!std::isfinite(mm))return;int64_t u=mm2um(mm);if(u<0)return;
        if(um2mm(u)+newHeight>pb.zmax+1e-9){++cnt.heightRejects;return;}
        if(seen.insert(u).second)vals.push_back({um2mm(u),exact});
    };
    if(budget.expired()){cnt.canceled=true;return {};}
    // Exact contact/boundary Z candidates first.
    add(0,true);
    add(pb.zmax-newHeight,false);
    for(size_t qi=0;qi<state.placements.size();++qi){
        if((qi&31)==0&&budget.expired()){cnt.canceled=true;return vals;}
        const auto&q=state.placements[qi];const auto&qo=oriented_of(pb,q);
        double qz=um2mm(q.z_um), qtop=qz+qo.height;
        add(qtop,true);           // new bottom on prior top
        add(qz-newHeight,true);   // new top under prior bottom
        add(qz,true);             // same bottom level, side contact possible
        add(qtop-newHeight,true); // same top level
    }
    double maxz=pb.zmax-newHeight;int64_t step=max<int64_t>(1,mm2um(cfg.sample_step_mm));size_t made=0;
    for(int64_t u=0;u<=mm2um(maxz)+step/2;u+=step){
        if((made&63)==0&&budget.expired()){cnt.canceled=true;return vals;}
        add(um2mm(u),false);
        if(++made>=4096){cnt.truncated=true;break;}
    }
    int64_t endu=mm2um(maxz);if(endu>=0)add(um2mm(endu),false);
    return vals;
}
static XYSet make_xy_candidates(const Problem&pb,const State&state,const OrientedShape&o,const SearchConfig&cfg,const SearchBudget&budget,size_t outputLimit,GenCounters&cnt){
    XYSet set;
    const double W=o.bboxW,D=o.bboxD,L=pb.boxL,B=pb.boxW;
    if(budget.expired()){cnt.canceled=true;return set;}
    size_t categoryCap=max<size_t>(64,min<size_t>(1024,outputLimit));
    vector<XYPoint> cats[4];
    unordered_set<uint64_t> seenAll;
    auto add_cat=[&](int cat,double x,double y)->bool{
        if(!std::isfinite(x)||!std::isfinite(y))return false;
        if(x>=-1e-6&&x<0)x=0;if(y>=-1e-6&&y<0)y=0;
        if(x<-1e-6||y<-1e-6||x>L-W+1e-6||y>B-D+1e-6)return false;
        uint64_t xu=(uint32_t)mm2um(x),yu=(uint32_t)mm2um(y);uint64_t k=(xu<<32)|yu;
        if(!seenAll.insert(k).second)return false;
        cats[cat].push_back({x,y,(uint8_t)cat});return true;
    };
    // Explicit corners and centre are always first-class source candidates.
    add_cat(0,0,0);add_cat(0,max(0.0,L-W),0);add_cat(0,0,max(0.0,B-D));
    add_cat(0,max(0.0,L-W),max(0.0,B-D));add_cat(0,max(0.0,(L-W)*0.5),max(0.0,(B-D)*0.5));
    vector<Vec2> exact;vector<double> xc,yc,samplex,sampley;
    unordered_set<int64_t> xseen,yseen,exactSeen;
    auto add_exact=[&](Vec2 q){if(!std::isfinite(q.x)||!std::isfinite(q.y))return;int64_t x=mm2um(q.x),y=mm2um(q.y);uint64_t k=((uint64_t)(uint32_t)x<<32)|(uint32_t)y;if(exactSeen.insert(k).second)exact.push_back(q);};
    auto add_x=[&](double x){if(!std::isfinite(x))return;if(x>=-1e-6&&x<0)x=0;if(x<-1e-6||x>L-W+1e-6)return;int64_t u=mm2um(x);if(xseen.insert(u).second)xc.push_back(x);};
    auto add_y=[&](double y){if(!std::isfinite(y))return;if(y>=-1e-6&&y<0)y=0;if(y<-1e-6||y>B-D+1e-6)return;int64_t u=mm2um(y);if(yseen.insert(u).second)yc.push_back(y);};
    add_x(0);add_x(L-W);add_y(0);add_y(B-D);
    for(auto&q:state.placements){const auto&qo=oriented_of(pb,q);double qx=um2mm(q.x_um),qy=um2mm(q.y_um);
        add_x(qx-W);add_x(qx+qo.bboxW);add_y(qy-D);add_y(qy+qo.bboxD);
    }
    struct Align{Vec2 n;double d;};vector<Align> aligns;
    size_t alignCap=min<size_t>(384,max<size_t>(64,outputLimit/8));
    auto add_align=[&](Vec2 n,double d){
        Vec2 t=n*d;add_exact(t);add_x(t.x);add_y(t.y);
        if(aligns.size()>=alignCap){set.truncated[1]=1;return;}
        aligns.push_back({n,d});
    };
    auto consider_target=[&](const SideFace&sf,Vec2 targetPoint,Vec2 targetNormal){
        if(dot2(sf.normal,targetNormal)>-0.9995)return;
        double d=dot2(sf.normal,targetPoint)-sf.offset;add_align(sf.normal,d);
    };
    size_t edgeWork=0;
    for(auto&sf:o.sides){
        if((edgeWork&31)==0&&budget.expired()){cnt.canceled=true;return set;}++edgeWork;
        for(auto&w:box_walls(pb))consider_target(sf,w.point,w.inward);
        for(auto&q:state.placements){const auto&qo=oriented_of(pb,q);Vec2 qp{um2mm(q.x_um),um2mm(q.y_um)};
            for(auto&qf:qo.sides)consider_target(sf,qf.a+qp,qf.normal);
        }
    }
    size_t pairs=0,pairCap=min<size_t>(2048,max<size_t>(64,outputLimit));
    for(size_t i=0;i<aligns.size();++i)for(size_t j=i+1;j<aligns.size();++j){
        if((pairs&127)==0&&budget.expired()){cnt.canceled=true;return set;}
        Vec2 n1=aligns[i].n,n2=aligns[j].n;double det=cross2(n1,n2);if(fabs(det)<1e-8)continue;
        double d1=aligns[i].d,d2=aligns[j].d;Vec2 t{(d1*n2.y-d2*n1.y)/det,(n1.x*d2-n2.x*d1)/det};add_exact(t);
        if(++pairs>=pairCap){set.truncated[1]=1;break;}
    }
    size_t sampleCap=512;
    auto sample_range=[&](double maxv,vector<double>&out){
        if(maxv<-1e-7)return;size_t n=0;
        for(double v=0;v<=maxv+1e-9;v+=cfg.sample_step_mm){if((n&31)==0&&budget.expired()){cnt.canceled=true;return;}out.push_back(v);if(++n>=sampleCap){set.truncated[3]=1;break;}}
        if(out.empty()||fabs(out.back()-maxv)>1e-7)out.push_back(maxv);
    };
    sample_range(L-W,samplex);sample_range(B-D,sampley);
    // Exact alignments category.
    size_t exactTake=min(exact.size(),categoryCap);
    for(size_t i=0;i<exactTake;++i)add_cat(1,exact[i].x,exact[i].y);
    if(exact.size()>categoryCap)set.truncated[1]=1;
    // Aligned/sample product categories, generated with their own caps.
    auto appendProduct=[&](int cat,const vector<double>&xs,const vector<double>&ys){
        if(xs.empty()||ys.empty())return;size_t total=xs.size()*ys.size();size_t step=2654435761ULL%total;if(step==0)step=1;
        while(std::gcd(step,total)!=1)++step;size_t made=0;
        for(size_t k=0;k<total&&made<categoryCap;++k){
            if((k&127)==0&&budget.expired()){cnt.canceled=true;return;}
            size_t idx=(k*step)%total;size_t ix=idx/ys.size(),iy=idx%ys.size();
            if(add_cat(cat,xs[ix],ys[iy]))++made;
        }
        if(total>categoryCap)set.truncated[cat]=1;
    };
    appendProduct(2,xc,yc);appendProduct(3,samplex,sampley);
    // Interleave sources round-robin so no source can monopolize the XY cap.
    size_t idx[4]={0,0,0,0};bool progress=true;
    while(set.points.size()<outputLimit&&progress){progress=false;
        for(int c=0;c<4&&set.points.size()<outputLimit;++c){if(idx[c]<cats[c].size()){set.points.push_back(cats[c][idx[c]++]);progress=true;}}
    }
    for(int c=0;c<4;++c)set.generated[c]=cats[c].size();
    if(set.points.size()<set.generated[0]+set.generated[1]+set.generated[2]+set.generated[3])set.overallTruncated=true;
    if(set.overallTruncated||set.truncated[0]||set.truncated[1]||set.truncated[2]||set.truncated[3])cnt.truncated=true;
    return set;
}
static shared_ptr<CandidateGenerationContext> make_context(const Problem&pb,const State&state,int type){
    auto ctx=make_shared<CandidateGenerationContext>();ctx->type=type;
    const auto&pt=pb.parts[(size_t)type];
    for(size_t vi=0;vi<pt.versions.size();++vi){
        if(!pt.versions[vi].capacity_valid)continue;
        for(size_t oi=0;oi<pt.versions[vi].orientations.size();++oi){const auto&o=pt.versions[vi].orientations[oi];
            if(o.bboxW>pb.boxL+1e-6||o.bboxD>pb.boxW+1e-6||o.height>pb.zmax+1e-6)continue;
            CandidateGroup g;g.vi=(int)vi;g.oi=(int)oi;ctx->groups.push_back(move(g));}
    }
    ctx->collisionGrid.build(pb,state);
    return ctx;
}
static bool prepare_group(CandidateGenerationContext&ctx,size_t gi,const Problem&pb,const State&state,const PartType&pt,const SearchConfig&cfg,const SearchBudget&budget){
    auto&g=ctx.groups[gi];if(g.initialized)return true;
    const auto&o=pt.versions[(size_t)g.vi].orientations[(size_t)g.oi];
    auto zs=make_z_candidates(pb,state,o.height,cfg,budget,ctx.cnt);ctx.zExactGenerated+=count_if(zs.begin(),zs.end(),[](const ZCandidate&z){return z.exactContact;});
    ctx.zSampleGenerated+=count_if(zs.begin(),zs.end(),[](const ZCandidate&z){return !z.exactContact;});
    if(ctx.cnt.canceled)return false;
    XYSet xys=make_xy_candidates(pb,state,o,cfg,budget,max<size_t>(512,min<size_t>(4096,cfg.max_candidates_per_state*32)),ctx.cnt);
    if(ctx.cnt.canceled)return false;
    for(int c=0;c<4;++c){ctx.xyGenerated[c]+=xys.generated[c];if(xys.truncated[c])ctx.xyTruncated[c]++;}
    for(auto&z:zs){if(z.exactContact)g.zExact.push_back(z);else g.zSample.push_back(z);}
    g.xys=move(xys.points);g.initialized=true;
    if((g.zExact.empty()&&g.zSample.empty())||g.xys.empty()){g.exhausted=true;g.planEmpty=true;g.noAccept=true;}
    return true;
}
enum class GroupAttemptResult {Accepted,Rejected,Exhausted,Canceled};
static GroupAttemptResult try_group_attempt(CandidateGenerationContext&ctx,CandidateGroup&g,const Problem&pb,const State&state,const OrientedShape&o,const SearchConfig&cfg,const SearchBudget&budget){
    while(true){
        if(budget.expired()){ctx.canceled=true;return GroupAttemptResult::Canceled;}
        ZCandidate zc;XYPoint xy;
        bool exactAvailable=!g.zExact.empty()&&g.exactXYIndex<g.xys.size()&&g.exactZIndex<g.zExact.size();
        bool sampleAvailable=!g.zSample.empty()&&g.sampleXYIndex<g.xys.size()&&g.sampleZIndex<g.zSample.size();
        if(!exactAvailable&&!sampleAvailable){g.exhausted=true;return GroupAttemptResult::Exhausted;}
        bool takeExact;
        if(exactAvailable&&sampleAvailable){takeExact=g.preferExact;g.preferExact=!g.preferExact;}
        else takeExact=exactAvailable;
        if(takeExact){
            zc=g.zExact[g.exactZIndex];xy=g.xys[g.exactXYIndex];
            if(++g.exactZIndex>=g.zExact.size()){g.exactZIndex=0;++g.exactXYIndex;}
        }else{
            zc=g.zSample[g.sampleZIndex];xy=g.xys[g.sampleXYIndex];
            if(++g.sampleZIndex>=g.zSample.size()){g.sampleZIndex=0;++g.sampleXYIndex;}
        }
        Placement p; p.type=ctx.type;p.version=g.vi;p.orient=g.oi;p.x_um=mm2um(xy.x);p.y_um=mm2um(xy.y);p.z_um=mm2um(zc.z);
        string tk=to_string(g.vi)+"|"+to_string(g.oi)+"|"+to_string(p.x_um)+"|"+to_string(p.y_um)+"|"+to_string(p.z_um);
        if(!ctx.tried.insert(tk).second){++ctx.cnt.duplicatesSkipped;continue;}
        ++g.attempts;++ctx.cnt.attempts;
        ++ctx.xyAttempts[xy.source];if(zc.exactContact)++ctx.zExactAttempts;else ++ctx.zSampleAttempts;
        if(!placement_in_bounds(pb,p,1e-6)){++ctx.cnt.boundsRejects;++g.boundsRejects;return GroupAttemptResult::Rejected;}
        if(um2mm(p.z_um)+o.height>pb.zmax+1e-9){++ctx.cnt.heightRejects;++g.heightRejects;return GroupAttemptResult::Rejected;}
        bool coll=false,collCanceled=false;
        auto collStart=chrono::steady_clock::now();
        vector<int> nearby;ctx.collisionGrid.query(um2mm(p.x_um),um2mm(p.y_um),um2mm(p.x_um)+o.bboxW,um2mm(p.y_um)+o.bboxD,nearby);
        if(!nearby.empty()){
            Poly candidateWorld=world_footprint(o,p);double cz0=um2mm(p.z_um);
            for(size_t ki=0;ki<nearby.size();++ki){int qi=nearby[ki];if((ki&15)==0&&budget.expired()){collCanceled=true;break;}if(candidate_collides_cached(o,cz0,candidateWorld,ctx.collisionGrid,qi,cfg.collision_eps_mm)){coll=true;break;}}
        }
        ctx.collisionNs+=(uint64_t)chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now()-collStart).count();
        if(collCanceled){ctx.canceled=true;return GroupAttemptResult::Canceled;}
        if(coll){++ctx.cnt.collisionRejects;++g.collisionRejects;return GroupAttemptResult::Rejected;}
        auto contactStart=chrono::steady_clock::now();
        ContactFastResult cfr;
        bool contactOk=evaluate_contacts_fast(pb,p,state.placements,cfg,&ctx.collisionGrid,&cfr);
        ctx.contactNs+=(uint64_t)chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now()-contactStart).count();
        ++ctx.fastContactCalls;
        if(cfr.satisfied)++ctx.fastContactEarlySuccess;
        if(cfr.usedFallback)++ctx.fastContactFallbacks;
        if(!contactOk){++ctx.cnt.contactRejects;++g.contactRejects;return GroupAttemptResult::Rejected;}
        ctx.candidates.push_back(p);++g.accepted;++ctx.cnt.accepted;return GroupAttemptResult::Accepted;
    }
}
static void advance_context(CandidateGenerationContext&ctx,const Problem&pb,const State&state,const PartType&pt,size_t targetAccepted,size_t attemptBudget,const SearchConfig&cfg,const SearchBudget&budget){
    size_t attemptsThisCall=0;bool firstRound=true;
    // Each call owns a fresh attempt budget.  Historical truncation flags must
    // not terminate a continuation that was given a larger budget.
    ctx.lastCallBudgetExhausted=false;
    while(true){
        bool progress=false;bool active=false;
        for(size_t gi=0;gi<ctx.groups.size();++gi){
            if(budget.expired()){ctx.canceled=true;break;}
            if(!firstRound&&ctx.candidates.size()>=targetAccepted)break;
            if(attemptsThisCall>=attemptBudget){ctx.lastCallBudgetExhausted=true;break;}
            auto&g=ctx.groups[gi];
            if(!g.initialized){if(!prepare_group(ctx,gi,pb,state,pt,cfg,budget)){active=true;break;}}
            if(g.exhausted)continue;
            active=true;
            const auto&o=pt.versions[(size_t)g.vi].orientations[(size_t)g.oi];
            auto r=try_group_attempt(ctx,g,pb,state,o,cfg,budget);
            if(r==GroupAttemptResult::Canceled){ctx.canceled=true;break;}
            if(r==GroupAttemptResult::Accepted||r==GroupAttemptResult::Rejected){++attemptsThisCall;progress=true;}
        }
        firstRound=false;
        if(ctx.canceled||ctx.lastCallBudgetExhausted)break;
        if(ctx.candidates.size()>=targetAccepted)break;
        if(!progress){if(active){ctx.allExhausted=true;}else ctx.allExhausted=true;break;}
    }
    bool targetReachedNow=ctx.candidates.size()>=targetAccepted;
    if(targetReachedNow)ctx.targetReached=true;
    if(ctx.lastCallBudgetExhausted){
        // Historical truncation for diagnostics; lastCallBudgetExhausted is the
        // only budget flag consulted by a subsequent advance_context call.
        ctx.budgetExhausted=true;ctx.truncated=true;
    }
    if(targetReachedNow&&!ctx.allExhausted)ctx.truncated=true;
    if(ctx.cnt.truncated)ctx.truncated=true;
    for(auto&g:ctx.groups){
        if(g.exhausted&&g.accepted==0&&!g.planEmpty)g.noAccept=true;
        if(!g.exhausted&&(ctx.lastCallBudgetExhausted||ctx.canceled||targetReachedNow))g.budgetUncovered=true;
        if(g.budgetUncovered)g.truncated=true;
    }
}
static void report_context_step(CandidateGenerationContext&ctx,Stats&stats,bool probe){
    size_t da=ctx.cnt.attempts-ctx.reportedAttempts;size_t dacc=ctx.cnt.accepted-ctx.reportedAccepted;
    size_t db=ctx.cnt.boundsRejects-ctx.reportedBounds, dh=ctx.cnt.heightRejects-ctx.reportedHeight;
    size_t dc=ctx.cnt.collisionRejects-ctx.reportedCollision, dct=ctx.cnt.contactRejects-ctx.reportedContact;
    uint64_t dcn=ctx.collisionNs-ctx.reportedCollisionNs,dtn=ctx.contactNs-ctx.reportedContactNs;
    stats.boundsRejects.fetch_add(db);stats.heightRejects.fetch_add(dh);
    stats.collisionRejects.fetch_add(dc);stats.contactRejects.fetch_add(dct);
    stats.collisionNs.fetch_add(dcn);stats.contactNs.fetch_add(dtn);
    if(probe){stats.probeAttempts.fetch_add(da);stats.probeAccepted.fetch_add(dacc);}
    else {stats.continuationAttempts.fetch_add(da);stats.continuationAccepted.fetch_add(dacc);}
    bool truncatedReport=ctx.truncated||ctx.budgetExhausted||ctx.targetReached||ctx.canceled;
    if(truncatedReport)stats.candidateTruncations.fetch_add(1,memory_order_relaxed);
    stats.recordGeneration(ctx.type,(int)da,(int)dacc,probe,truncatedReport);
    {
        lock_guard<mutex> lk(stats.detailMutex);
        for(auto&g:ctx.groups){
            string key=to_string(ctx.type)+"|"+to_string(g.vi)+"|"+to_string(g.oi);
            stats.orientationAttempts[key]+=g.attempts-g.reportedAttempts;
            stats.orientationAccepted[key]+=g.accepted-g.reportedAccepted;
            g.reportedAttempts=g.attempts;g.reportedAccepted=g.accepted;
            if(g.truncated&&!g.reportedTruncated){++stats.orientationTruncations[key];g.reportedTruncated=true;}
            if(g.budgetUncovered&&!g.reportedBudgetUncovered){++stats.orientationBudgetUncovered[key];g.reportedBudgetUncovered=true;}
            if(g.noAccept&&!g.reportedNoAccept){++stats.orientationExhaustedNoAccept[key];g.reportedNoAccept=true;}
        }
        for(int c=0;c<4;++c){
            string key=xy_source_name(c);
            stats.xySourceAttempts[key]+=ctx.xyAttempts[c]-ctx.reportedXYAttempts[c];
            stats.xySourceGenerated[key]+=ctx.xyGenerated[c]-ctx.reportedXYGenerated[c];
            stats.xySourceTruncated[key]+=ctx.xyTruncated[c]-ctx.reportedXYTruncated[c];
            ctx.reportedXYAttempts[c]=ctx.xyAttempts[c];ctx.reportedXYGenerated[c]=ctx.xyGenerated[c];ctx.reportedXYTruncated[c]=ctx.xyTruncated[c];
        }
        stats.contactFastCalls.fetch_add(ctx.fastContactCalls-ctx.reportedFastContactCalls);
        stats.contactFastEarlySuccess.fetch_add(ctx.fastContactEarlySuccess-ctx.reportedFastContactEarlySuccess);
        stats.contactFastFallbacks.fetch_add(ctx.fastContactFallbacks-ctx.reportedFastContactFallbacks);
        ctx.reportedFastContactCalls=ctx.fastContactCalls;ctx.reportedFastContactEarlySuccess=ctx.fastContactEarlySuccess;ctx.reportedFastContactFallbacks=ctx.fastContactFallbacks;
        stats.zExactAttempts.fetch_add(ctx.zExactAttempts-ctx.reportedZExactAttempts);
        stats.zSampleAttempts.fetch_add(ctx.zSampleAttempts-ctx.reportedZSampleAttempts);
        stats.zExactGenerated.fetch_add(ctx.zExactGenerated-ctx.reportedZExactGenerated);
        stats.zSampleGenerated.fetch_add(ctx.zSampleGenerated-ctx.reportedZSampleGenerated);
        ctx.reportedZExactAttempts=ctx.zExactAttempts;ctx.reportedZSampleAttempts=ctx.zSampleAttempts;
        ctx.reportedZExactGenerated=ctx.zExactGenerated;ctx.reportedZSampleGenerated=ctx.zSampleGenerated;
    }
    ctx.reportedAttempts=ctx.cnt.attempts;ctx.reportedAccepted=ctx.cnt.accepted;
    ctx.reportedBounds=ctx.cnt.boundsRejects;ctx.reportedHeight=ctx.cnt.heightRejects;
    ctx.reportedCollision=ctx.cnt.collisionRejects;ctx.reportedContact=ctx.cnt.contactRejects;
    ctx.reportedCollisionNs=ctx.collisionNs;ctx.reportedContactNs=ctx.contactNs;
}
static GenResult generate_candidates(const Problem& pb,const State&state,int chosenType,size_t limit,const SearchConfig&cfg,const SearchBudget&budget,Stats&stats,bool probe){
    GenResult res;if(chosenType<0||chosenType>=(int)state.remaining.size()||state.remaining[chosenType]<=0||pb.parts[(size_t)chosenType].phase!=state.phase)return res;
    if(probe)stats.probeGenerationCalls.fetch_add(1,memory_order_relaxed);else stats.fullGenerationCalls.fetch_add(1,memory_order_relaxed);
    auto ctx=make_context(pb,state,chosenType);if(ctx->groups.empty())return res;
    size_t attemptBudget=probe?cfg.probe_attempt_budget:cfg.expansion_attempt_budget;
    advance_context(*ctx,pb,state,pb.parts[(size_t)chosenType],limit,attemptBudget,cfg,budget);
    report_context_step(*ctx,stats,probe);
    res.candidates=ctx->candidates;res.cnt=ctx->cnt;res.cnt.canceled=ctx->canceled;res.cnt.truncated=ctx->truncated||ctx->budgetExhausted||ctx->targetReached;res.context=ctx;
    return res;
}
static void continue_selected_context(CandidateGenerationContext&ctx,const Problem&pb,const State&state,const PartType&pt,size_t targetCandidates,const SearchConfig&cfg,const SearchBudget&budget,Stats&stats){
    if(ctx.candidates.size()>=targetCandidates)return;
    advance_context(ctx,pb,state,pt,targetCandidates,cfg.expansion_attempt_budget,cfg,budget);
    report_context_step(ctx,stats,false);
}

struct TypeBranch {
    int type=-1;
    GenResult gen;
};
struct TypeChoice {
    vector<TypeBranch> branches;
    vector<DeadEndTypeInfo> probeInfo;
    bool canceled=false;
    size_t feasible_types=0;
    size_t shortlisted_types=0;
    size_t skipped_by_shortlist=0;
    size_t static_unfit=0;
};
// Cheap deterministic type order.  It does not generate geometry; it uses only
// the phase, static fit-orientation count, maximum envelope volume, orientation
// count, quantity and id.  This replaces probing every remaining type.
static bool cheap_type_less(const Problem&pb,int ta,int tb){
    const auto&A=pb.parts[(size_t)ta];const auto&B=pb.parts[(size_t)tb];
    if(A.static_fit_orientation_count!=B.static_fit_orientation_count)
        return A.static_fit_orientation_count<B.static_fit_orientation_count;
    if(fabs(A.static_max_bbox_volume-B.static_max_bbox_volume)>1e-9)
        return A.static_max_bbox_volume>B.static_max_bbox_volume;
    if(A.static_total_orientation_count!=B.static_total_orientation_count)
        return A.static_total_orientation_count<B.static_total_orientation_count;
    if(A.quantity!=B.quantity)return A.quantity>B.quantity;
    return A.id<B.id;
}
static TypeChoice choose_type_heuristic(const Problem&pb,const State&state,const SearchConfig&cfg,const SearchBudget&budget,Stats&stats){
    TypeChoice choice;
    vector<int> feasible;
    for(size_t t=0;t<pb.parts.size();++t){
        if(state.remaining[t]<=0||pb.parts[t].phase!=state.phase)continue;
        if(pb.parts[t].placeable_version_count==0||pb.parts[t].static_fit_orientation_count==0){
            stats.probeTypesStaticUnfit.fetch_add(1,memory_order_relaxed);
            DeadEndTypeInfo di;di.type_id=pb.parts[t].id;di.remaining=state.remaining[t];di.static_fit_orientation_count=pb.parts[t].static_fit_orientation_count;di.placeable_version_count=pb.parts[t].placeable_version_count;di.static_unfit=true;
            choice.probeInfo.push_back(move(di));
            continue;
        }
        feasible.push_back((int)t);
    }
    choice.feasible_types=feasible.size();
    if(feasible.empty())return choice;
    sort(feasible.begin(),feasible.end(),[&](int a,int b){return cheap_type_less(pb,a,b);});
    size_t batchSize=cfg.probe_shortlist==0?feasible.size():min(feasible.size(),cfg.probe_shortlist);
    choice.shortlisted_types=0;
    stats.probeShortlistCalls.fetch_add(1,memory_order_relaxed);
    size_t maxBranches=cfg.multi_type_branch?max<size_t>(1,cfg.max_type_branches):1;
    size_t probed=0;
    for(size_t batchStart=0;batchStart<feasible.size();batchStart+=batchSize){
        size_t batchEnd=min(feasible.size(),batchStart+batchSize);
        vector<TypeBranch> found;
        for(size_t i=batchStart;i<batchEnd;++i){
            int t=feasible[i];
            if(budget.expired()){choice.canceled=true;break;}
            size_t lim=min(cfg.probe_candidates,cfg.max_candidates_per_state);
            GenResult r;
            { ScopedNsTimer timer(stats.probeGenNs); r=generate_candidates(pb,state,t,lim,cfg,budget,stats,true); }
            ++probed;choice.shortlisted_types=probed;
            {
                DeadEndTypeInfo di;di.type_id=pb.parts[t].id;di.remaining=state.remaining[t];di.probed=true;
                di.static_fit_orientation_count=pb.parts[t].static_fit_orientation_count;di.placeable_version_count=pb.parts[t].placeable_version_count;
                di.attempts=r.context?r.context->cnt.attempts:r.cnt.attempts;di.accepted=r.candidates.size();
                di.canceled=r.cnt.canceled;
                if(r.context){
                    di.truncated=r.context->truncated||r.context->budgetExhausted;di.target_reached=r.context->targetReached;di.all_exhausted=r.context->allExhausted;
                    di.generated_candidates=r.context->candidates.size();
                    di.bounds_rejects=r.context->cnt.boundsRejects;di.height_rejects=r.context->cnt.heightRejects;
                    di.collision_rejects=r.context->cnt.collisionRejects;di.contact_rejects=r.context->cnt.contactRejects;
                    for(auto&g:r.context->groups){
                        ++di.groups;if(g.attempts>0)++di.groups_attempted;if(g.exhausted)++di.groups_exhausted;if(g.noAccept)++di.groups_no_accept;if(g.budgetUncovered)++di.groups_budget_uncovered;if(g.planEmpty)++di.groups_plan_empty;
                        DeadEndGroupInfo gi;gi.version=g.vi;gi.orient=g.oi;gi.attempts=g.attempts;gi.accepted=g.accepted;
                        gi.z_exact_generated=g.zExact.size();gi.z_sample_generated=g.zSample.size();gi.xy_generated=g.xys.size();
                        gi.bounds_rejects=g.boundsRejects;gi.height_rejects=g.heightRejects;gi.collision_rejects=g.collisionRejects;gi.contact_rejects=g.contactRejects;
                        gi.initialized=g.initialized;gi.exhausted=g.exhausted;gi.plan_empty=g.planEmpty;gi.no_accept=g.noAccept;
                        gi.truncated=g.truncated;gi.budget_uncovered=g.budgetUncovered;
                        di.group_details.push_back(move(gi));
                    }
                }
                choice.probeInfo.push_back(move(di));
            }
            if(r.cnt.canceled){choice.canceled=true;break;}
            if(r.candidates.empty())continue;
            TypeBranch br;br.type=t;br.gen=move(r);found.push_back(move(br));
        }
        if(!found.empty()){
            sort(found.begin(),found.end(),[&](const TypeBranch&a,const TypeBranch&b){
                size_t ca=a.gen.candidates.size(),cb=b.gen.candidates.size();
                if(ca!=cb)return ca<cb;
                double va=pb.parts[(size_t)a.type].static_max_bbox_volume,vb=pb.parts[(size_t)b.type].static_max_bbox_volume;
                if(fabs(va-vb)>1e-12)return va>vb;
                return pb.parts[(size_t)a.type].id<pb.parts[(size_t)b.type].id;
            });
            for(size_t i=0;i<found.size()&&i<maxBranches;++i)choice.branches.push_back(move(found[i]));
            break;
        }
        if(choice.canceled)break;
    }
    choice.skipped_by_shortlist=feasible.size()-probed;
    if(choice.skipped_by_shortlist)stats.probeTypesSkippedByShortlist.fetch_add(choice.skipped_by_shortlist,memory_order_relaxed);
    return choice;
}

static void record_failure_state(const Problem&pb,const State&parent,const TypeChoice&tc,const SearchBudget&budget,Stats&stats){
    DeadEndRecord rec;rec.depth=parent.placements.size();rec.phase=parent.phase;rec.state_key_b64=base64_encode(parent.key);
    for(auto&pl:parent.placements){const auto&pt=pb.parts[(size_t)pl.type];const auto&v=pt.versions[(size_t)pl.version];ostringstream ss;ss<<pt.id<<":"<<v.shape.version_id<<":o"<<pl.orient<<"@("<<fmt_num(um2mm(pl.x_um))<<","<<fmt_num(um2mm(pl.y_um))<<","<<fmt_num(um2mm(pl.z_um))<<")";rec.placements.push_back(ss.str());}
    bool anyCanceled=false,anyUncovered=false,anyTruncated=false,anyStaticUnfit=false;
    for(size_t t=0;t<pb.parts.size();++t){
        if(parent.remaining[t]<=0||pb.parts[t].phase!=parent.phase)continue;
        DeadEndTypeInfo di;di.type_id=pb.parts[t].id;di.remaining=parent.remaining[t];
        di.static_fit_orientation_count=pb.parts[t].static_fit_orientation_count;di.placeable_version_count=pb.parts[t].placeable_version_count;
        bool found=false;for(auto&x:tc.probeInfo)if(x.type_id==di.type_id){di=x;found=true;break;}
        if(!found){di.probed=false;di.static_unfit=(di.static_fit_orientation_count==0||di.placeable_version_count==0);}
        anyCanceled|=di.canceled;anyStaticUnfit|=di.static_unfit;
        anyTruncated|=di.truncated||di.target_reached;
        anyUncovered|=(!di.probed&&!di.static_unfit)||di.groups_budget_uncovered>0||(di.probed&&!di.all_exhausted&&di.accepted==0);
        rec.remaining_types.push_back(move(di));
    }
    if(budget.expired()||tc.canceled)rec.reason="probe_time_or_deadline_canceled";
    else if(anyUncovered)rec.reason="probe_budget_or_group_coverage_incomplete";
    else if(anyTruncated)rec.reason="probe_candidate_caps_hit_without_accepted_candidate";
    else if(anyStaticUnfit)rec.reason="some_remaining_types_statically_unfit";
    else rec.reason="all_planned_candidates_rejected_by_bounds_height_collision_or_contact";
    if(anyCanceled||anyTruncated||anyUncovered)stats.coverageIncompleteFailures.fetch_add(1,memory_order_relaxed);
    stats.recordDeadEnd(move(rec));
}
// ---------------------------------------------------------------------------
// Global de-duplication registry.  Each shard locks a hash bucket and compares
// the complete canonical key; equal hashes alone never merge two states.
// ---------------------------------------------------------------------------
class VisitedRegistry {
    static constexpr size_t SHARDS=64;
    struct Bucket { mutex m; unordered_map<uint64_t,vector<string>> byHash; };
    array<Bucket,SHARDS> shards;
    atomic<size_t> bytes{0};
public:
    bool try_register(const string& key,uint64_t hash){
        Bucket&b=shards[hash%SHARDS];
        lock_guard<mutex> lk(b.m);
        auto&v=b.byHash[hash];
        for(auto&s:v)if(s==key)return false;
        v.push_back(key); bytes.fetch_add(key.size()+32,memory_order_relaxed); return true;
    }
    bool insert_raw(const string& key){return try_register(key,fnv1a64(key));}
    size_t memory_bytes()const{return bytes.load(memory_order_relaxed);}
    vector<string> all_keys(){
        vector<string> out;
        for(auto&b:shards){lock_guard<mutex> lk(b.m);for(auto&[h,v]:b.byHash)for(auto&s:v)out.push_back(s);}
        return out;
    }
    size_t count(){
        size_t n=0;for(auto&b:shards){lock_guard<mutex> lk(b.m);for(auto&[h,v]:b.byHash)n+=v.size();}return n;
    }
    void clear(){
        for(auto&b:shards){lock_guard<mutex> lk(b.m);b.byHash.clear();}
        bytes.store(0,memory_order_relaxed);
    }
};

static size_t state_memory_bytes(const State&s){return s.key.size()+s.placements.size()*40+s.witness.size()*40+s.remaining.size()*4+64;}
static size_t vector_states_bytes(const vector<State>&v){size_t n=0;for(auto&s:v)n+=state_memory_bytes(s);return n;}

struct Solution {
    vector<Placement> witness;
    double total_height=0,lid_height=0;
    bool geometric_fit=false, content_fit=false, contacts_valid=false;
    string key;
    Json validation;
    Json selected_versions;
};
static bool verify_solution(const Problem&pb,const vector<Placement>&witness,const SearchConfig&cfg,Solution&sol,string&why){
    if(witness.empty()){why="empty solution";return false;}
    sol.witness=witness;
    double maxTop=0;
    unordered_map<int,vector<Placement>> prior;
    for(size_t i=0;i<witness.size();++i){
        const auto&p=witness[i]; const auto&o=oriented_of(pb,p);
        if(!placement_in_bounds(pb,p,1e-6)){why="placement "+to_string(i)+" is out of bounds";return false;}
        double top=um2mm(p.z_um)+o.height; maxTop=max(maxTop,top);
        if(top>pb.zmax+1e-9){why="placement "+to_string(i)+" exceeds hard top limit";return false;}
        for(size_t j=0;j<i;++j)if(placements_collide(pb,p,witness[j],cfg.collision_eps_mm)){why="placement "+to_string(i)+" collides with earlier placement";return false;}
        vector<Placement> earlier(witness.begin(),witness.begin()+i);
        auto cr=evaluate_contacts(pb,p,earlier,cfg);
        if(!cr.satisfied){why="placement "+to_string(i)+" does not have two distinct valid contact faces/points at insertion time";return false;}
    }
    // Completeness and capacity checks are separate.
    vector<int> used(pb.parts.size(),0); unordered_map<int,int> usedVersion;
    for(auto&p:witness){used[p.type]++;usedVersion[p.type]=p.version;if(!pb.parts[p.type].versions[p.version].capacity_valid){why="selected adjustable version fails capacity constraints";return false;}}
    for(size_t i=0;i<pb.parts.size();++i)if(used[i]!=pb.parts[i].quantity){why="not all parts of type "+pb.parts[i].id+" are present";return false;}
    sol.total_height=maxTop; sol.lid_height=maxTop-pb.boxH;
    if(sol.lid_height>10.0+1e-9){why="lid height exceeds 10 mm";return false;}
    sol.geometric_fit=true; sol.content_fit=true; sol.contacts_valid=true;
    Json v(Json::Object{});
    v["passed"]=true; v["bounds_ok"]=true; v["no_collisions"]=true; v["contact_rule_at_insertion"]=true; v["all_parts_present"]=true;
    v["hard_lid_limit_mm"]=10.0; v["lid_height_within_limit"]=sol.lid_height<=10.0+1e-9;
    sol.validation=v;
    Json ver(Json::Object{});
    for(size_t i=0;i<pb.parts.size();++i){
        if(pb.parts[i].adjustable.present){
            const auto&verdef=pb.parts[i].versions[usedVersion[i]];
            Vec3 outer=verdef.shape.base_box_size;double ix=0,iy=0,iz=0,cap=0;
            effective_version_inner_capacity(pb.parts[i],verdef,ix,iy,iz,cap);
            Json j(Json::Object{});j["version_id"]=verdef.shape.version_id;j["outer_size_mm"]=Json(Json::Array{outer.x,outer.y,outer.z});
            j["inner_size_mm"]=Json(Json::Array{ix,iy,iz});j["inner_capacity_ml"]=cap;j["required_volume_ml"]=pb.parts[i].adjustable.required_volume_ml;
            j["capacity_is_declared"]=verdef.declared_capacity_ml>=0;j["inner_size_is_declared"]=verdef.has_declared_inner;
            if(!verdef.capacity_source.empty())j["capacity_source"]=verdef.capacity_source;
            ver[pb.parts[i].id]=j;
        }
    }
    sol.selected_versions=ver;
    return true;
}

// ---------------------------------------------------------------------------
// Beam selection, parallel layer expansion
// ---------------------------------------------------------------------------
static vector<State> select_states_diverse(vector<State> in,size_t width,size_t maxPerBucket){
    if(in.empty()||width==0)return {};
    sort(in.begin(),in.end(),[](const State&a,const State&b){
        if(fabs(a.score-b.score)>1e-9)return a.score>b.score;
        return a.key<b.key;
    });
    vector<State> out; out.reserve(min(width,in.size()));
    unordered_map<string,size_t> bucketCount;
    auto bucket=[&](const State&s){ ostringstream o;o<<s.phase<<":"<<(int)floor(s.max_top+1e-9);return o.str(); };
    for(auto&s:in){
        auto&c=bucketCount[bucket(s)];
        if(c<maxPerBucket){out.push_back(s);++c;if(out.size()>=width)return out;}
    }
    for(auto&s:in){
        bool contains=false;for(auto&o:out)if(o.key==s.key){contains=true;break;}
        if(!contains){out.push_back(s);if(out.size()>=width)break;}
    }
    return out;
}
struct ExpansionResult {
    bool completed=true;
    vector<State> children;
};
struct LayerResult {
    vector<State> children;
    vector<State> pending;
    bool all_completed=true;
};
static ExpansionResult expand_one_state(const Problem&pb,const State&parent,const SearchConfig&cfg,const SearchBudget&budget,VisitedRegistry&registry,Stats&stats){
    ExpansionResult r;
    stats.expansionCalls.fetch_add(1,memory_order_relaxed);
    if(budget.expired()){r.completed=false;return r;}
    TypeChoice tc=choose_type_heuristic(pb,parent,cfg,budget,stats);
    if(tc.branches.empty()){
        record_failure_state(pb,parent,tc,budget,stats);
        if(tc.canceled)r.completed=false;
        return r;
    }
    if(tc.canceled)r.completed=false;
    stats.typeBranchesSelected.fetch_add(tc.branches.size(),memory_order_relaxed);
    size_t branchCount=tc.branches.size();
    size_t branchTarget=max<size_t>(1,cfg.max_candidates_per_state/branchCount);
    for(auto&br:tc.branches){
        stats.recordExpansion(parent.placements.size(),parent.phase,br.type);
        if(!br.gen.context){r.completed=false;continue;}
        size_t probeAttempts=br.gen.context->cnt.attempts;
        size_t probeCandidates=br.gen.context->candidates.size();
        stats.reusedProbeAttempts.fetch_add(probeAttempts,memory_order_relaxed);
        stats.reusedProbeCandidates.fetch_add(probeCandidates,memory_order_relaxed);
        { ScopedNsTimer timer(stats.continuationGenNs); continue_selected_context(*br.gen.context,pb,parent,pb.parts[(size_t)br.type],branchTarget,cfg,budget,stats); }
        if(br.gen.context->canceled)r.completed=false;
    }
    if(tc.canceled)r.completed=false;
    // Shared node candidate budget: round-robin branch candidate pools.
    vector<size_t> poolIndex(branchCount,0);
    size_t childrenCandidates=0;
    bool progress=true;
    while(childrenCandidates<cfg.max_candidates_per_state&&progress){
        progress=false;
        for(size_t bi=0;bi<branchCount&&childrenCandidates<cfg.max_candidates_per_state;++bi){
            auto&ctx=tc.branches[bi].gen.context;if(!ctx)continue;
            if(poolIndex[bi]>=ctx->candidates.size())continue;
            if(budget.expired()){r.completed=false;break;}
            Placement p=ctx->candidates[poolIndex[bi]++];
            ++childrenCandidates;progress=true;
            State child;
            { ScopedNsTimer timer(stats.stateKeyNs); child=make_child_state(pb,parent,p); }
            bool inserted=false;
            { ScopedNsTimer timer(stats.dedupNs); inserted=registry.try_register(child.key,child.hash); }
            if(inserted){
                stats.uniqueStates.fetch_add(1,memory_order_relaxed);
                stats.generatedChildren.fetch_add(1,memory_order_relaxed);
                stats.bumpMaxPlaced(child.placements.size());
                r.children.push_back(move(child));
            } else stats.duplicateHits.fetch_add(1,memory_order_relaxed);
        }
        if(budget.expired()){r.completed=false;break;}
    }
    if(r.completed)stats.nodesExpanded.fetch_add(1,memory_order_relaxed);
    return r;
}
static LayerResult expand_layer(const Problem&pb,const vector<State>&parents,const SearchConfig&cfg,SearchBudget&budget,VisitedRegistry&registry,Stats&stats){
    LayerResult out; out.pending.reserve(parents.size());
    if(parents.empty())return out;
    size_t nt=min<size_t>((size_t)max(1,cfg.threads),parents.size());
    vector<char> started(parents.size(),0);
    atomic<size_t> next{0};
    mutex resultMutex;
    auto worker=[&](){
        vector<State> local; vector<size_t> localPending;
        while(true){
            size_t i=next.fetch_add(1,memory_order_relaxed);
            if(i>=parents.size())break;
            if(budget.expired())break;
            if(!budget.acquire_expansion_slot())break;
            started[i]=1;
            auto r=expand_one_state(pb,parents[i],cfg,budget,registry,stats);
            // Keep every child that was already atomically registered, even when the
            // parent expansion was canceled.  Dropping them here would make them
            // permanently unreachable because the visited registry would suppress
            // them on the retry of this parent.
            for(auto&s:r.children)local.push_back(move(s));
            if(!r.completed)localPending.push_back(i);
        }
        lock_guard<mutex> lk(resultMutex);
        for(auto&s:local)out.children.push_back(move(s));
        for(size_t i:localPending)out.pending.push_back(parents[i]);
    };
    vector<thread> th;
    for(size_t i=1;i<nt;++i)th.emplace_back(worker);
    worker();
    for(auto&t:th)t.join();
    for(size_t i=0;i<parents.size();++i)if(!started[i])out.pending.push_back(parents[i]);
    out.all_completed=out.pending.empty();
    return out;
}

// ---------------------------------------------------------------------------
// Checkpoint / result serialization helpers
// ---------------------------------------------------------------------------
static Json placement_to_json(const Problem&pb,const Placement&p,bool detailed){
    Json j(Json::Object{});
    j["type_id"]=pb.parts[p.type].id;
    j["version_id"]=pb.parts[p.type].versions[p.version].shape.version_id;
    j["orientation_index"]=p.orient;
    if(detailed){
        const auto&o=oriented_of(pb,p);
        j["position_mm"]=Json(Json::Array{um2mm(p.x_um),um2mm(p.y_um),um2mm(p.z_um)});
        j["oriented_bbox_mm"]=Json(Json::Array{o.bboxW,o.bboxD,o.height});
        Json m(Json::Array{}); for(double v:o.transform)m.push_back(v);
        j["local_to_oriented_affine_row_major"]=m;
        Json g(Json::Array{});
        for(auto&q:o.footprint.outer)g.push_back(Json(Json::Array{q.x,q.y}));
        j["oriented_outer_polygon"]=g;
        if(!o.footprint.holes.empty()){Json hs(Json::Array{});for(auto&h:o.footprint.holes){Json hh(Json::Array{});for(auto&q:h)hh.push_back(Json(Json::Array{q.x,q.y}));hs.push_back(hh);}j["oriented_holes"]=hs;}
    } else {
        j["x_um"]=(int64_t)p.x_um;j["y_um"]=(int64_t)p.y_um;j["z_um"]=(int64_t)p.z_um;
    }
    return j;
}
static bool placement_from_json(const Problem&pb,const Json&j,Placement&p,string&why){
    string tid=j.at("type_id").s(); if(tid.empty()){why="placement missing type_id";return false;}
    int ti=-1;for(size_t i=0;i<pb.parts.size();++i)if(pb.parts[i].id==tid){ti=(int)i;break;}
    if(ti<0){why="unknown type_id in checkpoint/result: "+tid;return false;}
    string vid=j.at("version_id").s();int vi=-1;for(size_t i=0;i<pb.parts[ti].versions.size();++i)if(pb.parts[ti].versions[i].shape.version_id==vid){vi=(int)i;break;}
    if(vi<0){why="unknown version_id '"+vid+"' for part "+tid;return false;}
    int oi=(int)llround(j.at("orientation_index").n(-1)); if(oi<0||oi>=(int)pb.parts[ti].versions[vi].orientations.size()){why="invalid orientation_index";return false;}
    int64_t xu=0,yu=0,zu=0;
    if(j.has("x_um")){xu=(int64_t)llround(j.at("x_um").n());yu=(int64_t)llround(j.at("y_um").n());zu=(int64_t)llround(j.at("z_um").n());}
    else if(j.at("position_mm").is_arr()&&j.at("position_mm").a().size()==3){xu=mm2um(j.at("position_mm")[0].n());yu=mm2um(j.at("position_mm")[1].n());zu=mm2um(j.at("position_mm")[2].n());}
    else {why="placement missing position";return false;}
    p={ti,vi,oi,xu,yu,zu};return true;
}
static vector<Placement> parse_placements(const Problem&pb,const Json&arr,string&why){
    vector<Placement> out; if(!arr.is_arr()){why="expected placement array";return out;}
    for(auto&j:arr.a()){Placement p;if(!placement_from_json(pb,j,p,why))return {};out.push_back(p);}return out;
}
static State state_from_witness(const Problem&pb,const vector<Placement>&witness){
    State s; s.witness=witness; s.placements=witness; s.remaining.resize(pb.parts.size());for(size_t i=0;i<pb.parts.size();++i)s.remaining[i]=pb.parts[i].quantity;
    for(auto&p:witness){if(p.type<0||p.type>=(int)s.remaining.size()||s.remaining[p.type]<=0)throw runtime_error("invalid witness placement count");--s.remaining[p.type];}
    s.phase=3;for(int ph=0;ph<3;++ph){bool any=false;for(size_t i=0;i<pb.parts.size();++i)if(pb.parts[i].phase==ph&&s.remaining[i]>0){any=true;break;}if(any){s.phase=ph;break;}}
    rebuild_state_key(pb,s);return s;
}
static Json state_to_json(const Problem&pb,const State&s,bool detailed=false){
    Json j(Json::Object{});j["phase"]=s.phase;j["placed_count"]=(int64_t)s.placements.size();j["max_top_mm"]=s.max_top;j["placed_volume_mm3"]=s.placed_volume;
    Json ps(Json::Array{});for(auto&p:s.placements)ps.push_back(placement_to_json(pb,p,detailed));j["placements"]=ps;
    Json ws(Json::Array{});for(auto&p:s.witness)ws.push_back(placement_to_json(pb,p,detailed));j["witness"]=ws;
    return j;
}
static bool state_from_json(const Problem&pb,const Json&j,State&s,string&why){
    if(!j.at("placements").is_arr()){why="state missing placements";return false;}
    string e; auto placements=parse_placements(pb,j.at("placements"),e);if(!e.empty()){why=e;return false;}
    vector<Placement> witness;
    if(j.at("witness").is_arr()){witness=parse_placements(pb,j.at("witness"),e);if(!e.empty()){why=e;return false;}}
    if(witness.size()!=placements.size()){why="state witness and placements have different sizes";return false;}
    s=state_from_witness(pb,placements);
    // Reorder state.witness to match the stored insertion order.
    vector<char> used(placements.size(),0);
    vector<Placement> w2;
    for(auto&w:witness){
        bool found=false;
        for(size_t i=0;i<s.placements.size();++i)if(!used[i]&&s.placements[i]==w){used[i]=1;w2.push_back(s.placements[i]);found=true;break;}
        if(!found){why="witness placement not found in canonical placement set";return false;}
    }
    s.witness=move(w2);
    return true;
}
static Json solution_to_json(const Problem&pb,const Solution&sol,int index){
    Json j(Json::Object{});j["solution_id"]=index;j["total_height_mm"]=sol.total_height;j["lid_height_mm"]=sol.lid_height;
    j["validation"]=sol.validation;j["selected_adjustable_versions"]=sol.selected_versions;
    Json ps(Json::Array{});for(auto&p:sol.witness)ps.push_back(placement_to_json(pb,p,true));j["placements_in_valid_insertion_order"]=ps;
    return j;
}
static bool solution_from_json(const Problem&pb,const Json&j,const SearchConfig&cfg,Solution&sol,string&why){
    if(!j.at("placements_in_valid_insertion_order").is_arr()){why="solution missing placement order";return false;}
    vector<Placement> w=parse_placements(pb,j.at("placements_in_valid_insertion_order"),why);if(!why.empty())return false;
    Solution s;if(!verify_solution(pb,w,cfg,s,why))return false;
    State st=state_from_witness(pb,w);s.key=st.key;sol=move(s);return true;
}
static Json config_to_json(const SearchConfig&c){
    Json j=c.extra;
    j["threads"]=c.threads;j["time_budget_sec"]=c.time_budget_sec;j["beam_width"]=(int64_t)c.beam_width;
    j["max_candidates_per_state"]=(int64_t)c.max_candidates_per_state;j["probe_candidates"]=(int64_t)c.probe_candidates;
    j["probe_shortlist"]=(int64_t)c.probe_shortlist;
    j["probe_attempt_budget"]=(int64_t)c.probe_attempt_budget;
    j["expansion_attempt_budget"]=(int64_t)c.expansion_attempt_budget;
    j["multi_type_branch"]=c.multi_type_branch;
    j["max_type_branches"]=(int64_t)c.max_type_branches;
    j["max_expansions"]=(int64_t)c.max_expansions;j["max_solutions"]=(int64_t)c.max_solutions;j["max_local_states"]=(int64_t)c.max_local_states;
    j["sample_step_mm"]=c.sample_step_mm;j["contact_tol_mm"]=c.contact_tol_mm;j["collision_eps_mm"]=c.collision_eps_mm;
    j["point_distinct_eps_mm"]=c.point_distinct_eps_mm;j["memory_budget_mb"]=(int64_t)c.memory_budget_mb;
    j["checkpoint_every_layers"]=(int64_t)c.checkpoint_every_layers;j["max_states_per_height_bucket"]=(int64_t)c.max_states_per_height_bucket;
    j["produce_scad"]=c.produce_scad;j["seed"]=(int64_t)c.seed;
    j["retry_on_exhaustion"]=c.retry_on_exhaustion;j["retry_restart_from_root"]=c.retry_restart_from_root;j["retry_limit"]=(int64_t)c.retry_limit;j["retry_scale"]=c.retry_scale;
    return j;
}
static Json dead_end_to_json(const DeadEndRecord&r){
    Json j(Json::Object{});
    j["depth"]=(int64_t)r.depth;j["phase"]=r.phase;j["state_key_base64"]=r.state_key_b64;j["reason"]=r.reason;
    Json ps(Json::Array{});for(auto&x:r.placements)ps.push_back(x);j["placements"]=ps;
    Json ts(Json::Array{});
    for(auto&x:r.remaining_types){
        Json t(Json::Object{});
        t["type_id"]=x.type_id;t["remaining"]=x.remaining;
        t["static_fit_orientation_count"]=(int64_t)x.static_fit_orientation_count;
        t["placeable_version_count"]=(int64_t)x.placeable_version_count;
        t["probed"]=x.probed;t["static_unfit"]=x.static_unfit;
        t["attempts"]=(int64_t)x.attempts;t["accepted"]=(int64_t)x.accepted;
        t["generated_candidates"]=(int64_t)x.generated_candidates;
        t["bounds_rejects"]=(int64_t)x.bounds_rejects;t["height_rejects"]=(int64_t)x.height_rejects;
        t["collision_rejects"]=(int64_t)x.collision_rejects;t["contact_rejects"]=(int64_t)x.contact_rejects;
        t["groups"]=(int64_t)x.groups;t["groups_attempted"]=(int64_t)x.groups_attempted;
        t["groups_exhausted"]=(int64_t)x.groups_exhausted;t["groups_no_accept"]=(int64_t)x.groups_no_accept;
        t["groups_budget_uncovered"]=(int64_t)x.groups_budget_uncovered;t["groups_plan_empty"]=(int64_t)x.groups_plan_empty;
        t["canceled"]=x.canceled;t["truncated"]=x.truncated;t["target_reached"]=x.target_reached;t["all_exhausted"]=x.all_exhausted;
        Json gs(Json::Array{});
        for(auto&g:x.group_details){
            Json q(Json::Object{});
            q["version_index"]=g.version;q["orientation_index"]=g.orient;
            q["attempts"]=(int64_t)g.attempts;q["accepted"]=(int64_t)g.accepted;
            q["z_exact_generated"]=(int64_t)g.z_exact_generated;q["z_sample_generated"]=(int64_t)g.z_sample_generated;q["xy_generated"]=(int64_t)g.xy_generated;
            q["bounds_rejects"]=(int64_t)g.bounds_rejects;q["height_rejects"]=(int64_t)g.height_rejects;
            q["collision_rejects"]=(int64_t)g.collision_rejects;q["contact_rejects"]=(int64_t)g.contact_rejects;
            q["initialized"]=g.initialized;q["exhausted"]=g.exhausted;q["plan_empty"]=g.plan_empty;q["no_accept"]=g.no_accept;
            q["truncated"]=g.truncated;q["budget_uncovered"]=g.budget_uncovered;
            gs.push_back(move(q));
        }
        t["group_details"]=gs;
        ts.push_back(move(t));
    }
    j["remaining_types"]=ts;
    return j;
}
static DeadEndRecord dead_end_from_json(const Json&j){
    auto getnum=[](const Json&o,const char*key)->double{return o.has(key)?o.at(key).n(0):0.0;};
    auto getbool=[](const Json&o,const char*key)->bool{return o.has(key)&&o.at(key).b(false);};
    DeadEndRecord r;
    r.depth=(size_t)max(0.0,getnum(j,"depth"));r.phase=(int)llround(getnum(j,"phase"));
    r.state_key_b64=j.at("state_key_base64").s();r.reason=j.at("reason").s();
    if(j.at("placements").is_arr())for(auto&x:j.at("placements").a())if(x.is_str())r.placements.push_back(x.s());
    if(j.at("remaining_types").is_arr())for(auto&x:j.at("remaining_types").a()){
        DeadEndTypeInfo t;
        t.type_id=x.at("type_id").s();t.remaining=(int)llround(getnum(x,"remaining"));
        t.static_fit_orientation_count=(size_t)max(0.0,getnum(x,"static_fit_orientation_count"));
        t.placeable_version_count=(size_t)max(0.0,getnum(x,"placeable_version_count"));
        t.probed=getbool(x,"probed");t.static_unfit=getbool(x,"static_unfit");
        t.attempts=(size_t)max(0.0,getnum(x,"attempts"));t.accepted=(size_t)max(0.0,getnum(x,"accepted"));
        t.generated_candidates=(size_t)max(0.0,getnum(x,"generated_candidates"));
        t.bounds_rejects=(size_t)max(0.0,getnum(x,"bounds_rejects"));t.height_rejects=(size_t)max(0.0,getnum(x,"height_rejects"));
        t.collision_rejects=(size_t)max(0.0,getnum(x,"collision_rejects"));t.contact_rejects=(size_t)max(0.0,getnum(x,"contact_rejects"));
        t.groups=(size_t)max(0.0,getnum(x,"groups"));t.groups_attempted=(size_t)max(0.0,getnum(x,"groups_attempted"));
        t.groups_exhausted=(size_t)max(0.0,getnum(x,"groups_exhausted"));t.groups_no_accept=(size_t)max(0.0,getnum(x,"groups_no_accept"));
        t.groups_budget_uncovered=(size_t)max(0.0,getnum(x,"groups_budget_uncovered"));t.groups_plan_empty=(size_t)max(0.0,getnum(x,"groups_plan_empty"));
        t.canceled=getbool(x,"canceled");t.truncated=getbool(x,"truncated");t.target_reached=getbool(x,"target_reached");t.all_exhausted=getbool(x,"all_exhausted");
        if(x.has("group_details")&&x.at("group_details").is_arr())for(auto&q:x.at("group_details").a()){
            DeadEndGroupInfo g;
            g.version=(int)llround(getnum(q,"version_index"));g.orient=(int)llround(getnum(q,"orientation_index"));
            g.attempts=(size_t)max(0.0,getnum(q,"attempts"));g.accepted=(size_t)max(0.0,getnum(q,"accepted"));
            g.z_exact_generated=(size_t)max(0.0,getnum(q,"z_exact_generated"));g.z_sample_generated=(size_t)max(0.0,getnum(q,"z_sample_generated"));g.xy_generated=(size_t)max(0.0,getnum(q,"xy_generated"));
            g.bounds_rejects=(size_t)max(0.0,getnum(q,"bounds_rejects"));g.height_rejects=(size_t)max(0.0,getnum(q,"height_rejects"));
            g.collision_rejects=(size_t)max(0.0,getnum(q,"collision_rejects"));g.contact_rejects=(size_t)max(0.0,getnum(q,"contact_rejects"));
            g.initialized=getbool(q,"initialized");g.exhausted=getbool(q,"exhausted");g.plan_empty=getbool(q,"plan_empty");g.no_accept=getbool(q,"no_accept");
            g.truncated=getbool(q,"truncated");g.budget_uncovered=getbool(q,"budget_uncovered");
            t.group_details.push_back(move(g));
        }
        r.remaining_types.push_back(move(t));
    }
    return r;
}
static Json stats_to_json(const Stats&s){
    Json j(Json::Object{});
    j["nodes_expanded"]=(int64_t)s.nodesExpanded.load();j["expansion_calls"]=(int64_t)s.expansionCalls.load();j["unique_states"]=(int64_t)s.uniqueStates.load();
    j["duplicate_hits"]=(int64_t)s.duplicateHits.load();j["collision_rejects"]=(int64_t)s.collisionRejects.load();j["contact_rejects"]=(int64_t)s.contactRejects.load();
    j["bounds_rejects"]=(int64_t)s.boundsRejects.load();j["height_rejects"]=(int64_t)s.heightRejects.load();j["candidate_attempts"]=(int64_t)s.candidateAttempts.load();
    j["candidates_accepted"]=(int64_t)s.candidatesAccepted.load();j["candidate_truncations"]=(int64_t)s.candidateTruncations.load();j["beam_discards"]=(int64_t)s.beamDiscards.load();j["probe_attempts"]=(int64_t)s.probeAttempts.load();
    j["probe_accepted"]=(int64_t)s.probeAccepted.load();j["probe_generation_calls"]=(int64_t)s.probeGenerationCalls.load();j["full_generation_calls"]=(int64_t)s.fullGenerationCalls.load();j["generated_children"]=(int64_t)s.generatedChildren.load();
    j["probe_shortlist_calls"]=(int64_t)s.probeShortlistCalls.load();j["probe_types_skipped_by_shortlist"]=(int64_t)s.probeTypesSkippedByShortlist.load();j["probe_types_static_unfit"]=(int64_t)s.probeTypesStaticUnfit.load();
    j["reused_probe_attempts_for_expansion"]=(int64_t)s.reusedProbeAttempts.load();j["reused_probe_candidates_for_expansion"]=(int64_t)s.reusedProbeCandidates.load();
    j["continuation_attempts_for_expansion"]=(int64_t)s.continuationAttempts.load();j["continuation_accepted_for_expansion"]=(int64_t)s.continuationAccepted.load();j["type_branches_selected"]=(int64_t)s.typeBranchesSelected.load();j["solution_candidates"]=(int64_t)s.solutionCandidates.load();j["solution_verification_failures"]=(int64_t)s.solutionVerificationFailures.load();
    j["total_candidate_attempts_including_probe"]=(int64_t)(s.candidateAttempts.load()+s.probeAttempts.load()+s.continuationAttempts.load());
    j["total_accepted_candidates_including_probe"]=(int64_t)(s.candidatesAccepted.load()+s.probeAccepted.load()+s.continuationAccepted.load());
    j["peak_frontier"]=(int64_t)s.peakFrontier.load();j["peak_memory_bytes"]=(int64_t)s.peakMemoryBytes.load();j["canceled_expansions"]=(int64_t)s.canceledExpansions.load();
    j["coverage_incomplete_failures"]=(int64_t)s.coverageIncompleteFailures.load();
    j["max_placed_count"]=(int64_t)s.maxPlacedCount.load();
    {
        lock_guard<mutex> lk(s.detailMutex);
        auto toJsonMap=[&](const auto&m){Json o(Json::Object{});for(auto&[k,v]:m)o[to_string(k)]=(int64_t)v;return o;};
        j["expanded_by_depth"]=toJsonMap(s.expandedByDepth);
        j["expanded_by_phase"]=toJsonMap(s.expandedByPhase);
        j["expanded_by_type_index"]=toJsonMap(s.expandedByType);
        j["candidate_truncations_by_type_index"]=toJsonMap(s.truncationsByType);
        j["probe_truncations_by_type_index"]=toJsonMap(s.probeTruncationsByType);
        j["candidate_attempts_by_type_index"]=toJsonMap(s.attemptsByType);
        j["candidate_accepts_by_type_index"]=toJsonMap(s.acceptedByType);
        auto toJsonStringMap=[&](const auto&m){Json o(Json::Object{});for(auto&[k,v]:m)o[k]=(int64_t)v;return o;};
        j["candidate_attempts_by_version_orientation"]=toJsonStringMap(s.orientationAttempts);
        j["candidate_accepts_by_version_orientation"]=toJsonStringMap(s.orientationAccepted);
        j["candidate_truncations_by_version_orientation"]=toJsonStringMap(s.orientationTruncations);
        j["orientation_budget_uncovered"]=toJsonStringMap(s.orientationBudgetUncovered);
        j["orientation_exhausted_no_accept"]=toJsonStringMap(s.orientationExhaustedNoAccept);
        j["xy_source_attempts"]=toJsonStringMap(s.xySourceAttempts);
        j["xy_source_generated"]=toJsonStringMap(s.xySourceGenerated);
        j["xy_source_truncated"]=toJsonStringMap(s.xySourceTruncated);
        Json de(Json::Array{});for(auto&r:s.deadEnds)de.push_back(dead_end_to_json(r));j["dead_ends"]=de;
        Json ls(Json::Array{});
        for(auto&x:s.layerStats){
            Json q(Json::Object{});
            q["layer_index"]=(int64_t)x.layer_index;q["parent_depth"]=x.parent_depth;q["phase"]=x.phase;
            q["parents"]=(int64_t)x.parents;q["children_generated"]=(int64_t)x.children_generated;
            q["pending_parents"]=(int64_t)x.pending_parents;q["open_children"]=(int64_t)x.open_children;
            q["expanded_nodes_delta"]=(int64_t)x.expanded_nodes_delta;
            q["beam_input"]=(int64_t)x.beam_input;q["beam_kept"]=(int64_t)x.beam_kept;q["beam_discards"]=(int64_t)x.beam_discards;
            q["layer_completed"]=x.layer_completed;q["start_elapsed_sec"]=x.start_elapsed_sec;q["wall_sec"]=x.wall_sec;
            ls.push_back(move(q));
        }
        j["layer_stats"]=ls;
    }
    j["contact_fast_calls"]=(int64_t)s.contactFastCalls.load();
    j["contact_fast_early_success"]=(int64_t)s.contactFastEarlySuccess.load();
    j["contact_fast_fallbacks"]=(int64_t)s.contactFastFallbacks.load();
    j["z_exact_attempts"]=(int64_t)s.zExactAttempts.load();j["z_sample_attempts"]=(int64_t)s.zSampleAttempts.load();
    j["z_exact_generated"]=(int64_t)s.zExactGenerated.load();j["z_sample_generated"]=(int64_t)s.zSampleGenerated.load();
    Json tb(Json::Object{});
    auto ns2s=[](uint64_t ns){return (double)ns/1e9;};
    tb["candidate_generation_full_sec"]=ns2s(s.candidateGenNs.load());
    tb["candidate_generation_probe_sec"]=ns2s(s.probeGenNs.load());
    tb["candidate_generation_continuation_sec"]=ns2s(s.continuationGenNs.load());
    tb["collision_subset_sec"]=ns2s(s.collisionNs.load());
    tb["contact_subset_sec"]=ns2s(s.contactNs.load());
    tb["state_key_sec"]=ns2s(s.stateKeyNs.load());
    tb["dedup_registry_sec"]=ns2s(s.dedupNs.load());
    tb["beam_selection_sec"]=ns2s(s.beamSelectionNs.load());
    tb["checkpoint_io_sec"]=ns2s(s.checkpointIoNs.load());
    tb["note"]="Values are aggregate worker work time summed across threads; they may exceed wall runtime (statistics.runtime_sec). candidate_generation_full/probe/continuation are separate generation phases. collision_subset_sec and contact_subset_sec are already included inside those phase times and must not be added again.";
    j["time_breakdown_sec"]=tb;
    return j;
}
static void load_stats(const Json&j,Stats&s){
    auto g=[&](const char*k){return (size_t)max(0.0,(j.has(k)?j.at(k).n(0):0.0));};
    s.nodesExpanded.store(g("nodes_expanded"));s.expansionCalls.store(g("expansion_calls"));s.uniqueStates.store(g("unique_states"));
    s.duplicateHits.store(g("duplicate_hits"));s.collisionRejects.store(g("collision_rejects"));s.contactRejects.store(g("contact_rejects"));
    s.boundsRejects.store(g("bounds_rejects"));s.heightRejects.store(g("height_rejects"));s.candidateAttempts.store(g("candidate_attempts"));
    s.candidatesAccepted.store(g("candidates_accepted"));s.candidateTruncations.store(g("candidate_truncations"));s.beamDiscards.store(g("beam_discards"));s.probeAttempts.store(g("probe_attempts"));
    s.probeAccepted.store(g("probe_accepted"));s.probeGenerationCalls.store(g("probe_generation_calls"));s.fullGenerationCalls.store(g("full_generation_calls"));s.generatedChildren.store(g("generated_children"));
    s.probeShortlistCalls.store(g("probe_shortlist_calls"));s.probeTypesSkippedByShortlist.store(g("probe_types_skipped_by_shortlist"));s.probeTypesStaticUnfit.store(g("probe_types_static_unfit"));
    s.reusedProbeAttempts.store(g("reused_probe_attempts_for_expansion"));s.reusedProbeCandidates.store(g("reused_probe_candidates_for_expansion"));
    s.continuationAttempts.store(g("continuation_attempts_for_expansion"));s.continuationAccepted.store(g("continuation_accepted_for_expansion"));s.typeBranchesSelected.store(g("type_branches_selected"));s.solutionCandidates.store(g("solution_candidates"));s.solutionVerificationFailures.store(g("solution_verification_failures"));
    s.peakFrontier.store(g("peak_frontier"));s.peakMemoryBytes.store(g("peak_memory_bytes"));s.canceledExpansions.store(g("canceled_expansions"));
    s.coverageIncompleteFailures.store(g("coverage_incomplete_failures"));
    s.maxPlacedCount.store(g("max_placed_count"));
    auto loadMap=[&](const char*k,auto&m){m.clear();if(j.at(k).is_obj())for(auto&[kk,v]:j.at(k).o())m[(long long)stoll(kk)]=(size_t)max(0.0,v.n(0));};
    {
        lock_guard<mutex> lk(s.detailMutex);
        loadMap("expanded_by_depth",s.expandedByDepth);
        loadMap("expanded_by_phase",s.expandedByPhase);
        loadMap("expanded_by_type_index",s.expandedByType);
        loadMap("candidate_truncations_by_type_index",s.truncationsByType);
        loadMap("probe_truncations_by_type_index",s.probeTruncationsByType);
        loadMap("candidate_attempts_by_type_index",s.attemptsByType);
        loadMap("candidate_accepts_by_type_index",s.acceptedByType);
        auto loadStringMap=[&](const char*k,auto&m){m.clear();if(j.at(k).is_obj())for(auto&[kk,v]:j.at(k).o())m[kk]=(size_t)max(0.0,v.n(0));};
        loadStringMap("candidate_attempts_by_version_orientation",s.orientationAttempts);
        loadStringMap("candidate_accepts_by_version_orientation",s.orientationAccepted);
        loadStringMap("candidate_truncations_by_version_orientation",s.orientationTruncations);
        loadStringMap("orientation_budget_uncovered",s.orientationBudgetUncovered);
        loadStringMap("orientation_exhausted_no_accept",s.orientationExhaustedNoAccept);
        loadStringMap("xy_source_attempts",s.xySourceAttempts);
        loadStringMap("xy_source_generated",s.xySourceGenerated);
        loadStringMap("xy_source_truncated",s.xySourceTruncated);
        s.deadEnds.clear();if(j.at("dead_ends").is_arr())for(auto&x:j.at("dead_ends").a())s.deadEnds.push_back(dead_end_from_json(x));
        s.layerStats.clear();
        if(j.has("layer_stats")&&j.at("layer_stats").is_arr())for(auto&x:j.at("layer_stats").a()){
            LayerRunStat q;
            q.layer_index=(size_t)max(0.0,x.at("layer_index").n(0));q.parent_depth=(int)llround(x.at("parent_depth").n(0));q.phase=(int)llround(x.at("phase").n(0));
            q.parents=(size_t)max(0.0,x.at("parents").n(0));q.children_generated=(size_t)max(0.0,x.at("children_generated").n(0));
            q.pending_parents=(size_t)max(0.0,x.at("pending_parents").n(0));q.open_children=(size_t)max(0.0,x.at("open_children").n(0));
            q.expanded_nodes_delta=(size_t)max(0.0,x.at("expanded_nodes_delta").n(0));
            q.beam_input=(size_t)max(0.0,x.at("beam_input").n(0));q.beam_kept=(size_t)max(0.0,x.at("beam_kept").n(0));q.beam_discards=(size_t)max(0.0,x.at("beam_discards").n(0));
            q.layer_completed=x.at("layer_completed").b(false);q.start_elapsed_sec=x.at("start_elapsed_sec").n(0);q.wall_sec=x.at("wall_sec").n(0);
            s.layerStats.push_back(move(q));
        }
    }
    s.contactFastCalls.store(g("contact_fast_calls"));s.contactFastEarlySuccess.store(g("contact_fast_early_success"));s.contactFastFallbacks.store(g("contact_fast_fallbacks"));
    s.zExactAttempts.store(g("z_exact_attempts"));s.zSampleAttempts.store(g("z_sample_attempts"));s.zExactGenerated.store(g("z_exact_generated"));s.zSampleGenerated.store(g("z_sample_generated"));
    if(j.at("time_breakdown_sec").is_obj()){
        auto&tb=j.at("time_breakdown_sec");
        auto sec=[&](const char*k){return (uint64_t)max(0.0,tb.at(k).n(0)*1e9);};
        s.candidateGenNs.store(sec("candidate_generation_full_sec"));s.probeGenNs.store(sec("candidate_generation_probe_sec"));s.continuationGenNs.store(sec("candidate_generation_continuation_sec"));
        s.collisionNs.store(sec("collision_subset_sec"));s.contactNs.store(sec("contact_subset_sec"));
        s.stateKeyNs.store(sec("state_key_sec"));s.dedupNs.store(sec("dedup_registry_sec"));
        s.beamSelectionNs.store(sec("beam_selection_sec"));s.checkpointIoNs.store(sec("checkpoint_io_sec"));
    }
}

static string encode_visited_bytes(VisitedRegistry&reg){
    auto keys=reg.all_keys();string blob;
    for(auto&k:keys){uint32_t n=(uint32_t)k.size();blob+=pack_i32((int32_t)n);blob+=k;}
    return base64_encode(blob);
}
static bool decode_visited_bytes(const string&b64,vector<string>&keys,string&why){
    string blob=base64_decode(b64);keys.clear();size_t p=0;
    while(p<blob.size()){
        if(p+4>blob.size()){why="truncated visited-key blob";return false;}
        uint32_t n=0;for(int i=0;i<4;++i)n|=(uint32_t)(unsigned char)blob[p+i]<<(8*i);p+=4;
        if(p+n>blob.size()){why="truncated visited-key payload";return false;}
        keys.push_back(blob.substr(p,n));p+=n;
    }
    return true;
}

struct SearchRunState {
    vector<State> frontier;
    bool open_active=false;
    vector<State> open_parents;
    vector<State> open_children;
    array<vector<State>,3> phase_boundaries;
    vector<State> local_states;
    vector<Solution> solutions;
    string status="running";
    bool search_complete=false;
    bool frontier_exhausted=false;
    bool coverage_incomplete=false;
    size_t retry_rounds=0;
    double accumulated_time_sec=0;
};
static void save_checkpoint_file(const string&fn,const Problem&pb,const SearchConfig&cfg,const Stats&stats,VisitedRegistry&registry,const SearchRunState&run,double run_elapsed_sec){
    if(fn.empty())return;
    Json j(Json::Object{});
    j["schema"]="cavity-packer-checkpoint/v1";
    j["candidate_policy_version"]=CANDIDATE_POLICY_VERSION;
    j["input_version"]=pb.input_version;
    j["constraints_version"]=pb.full_hash;
    j["full_input_hash"]=pb.full_hash;
    j["fixed_input_hash"]=pb.fixed_hash;
    j["input_path"]=pb.source_path;
    j["saved_unix_time"]=(double)chrono::duration<double>(chrono::system_clock::now().time_since_epoch()).count();
    j["search_time_sec"]=run.accumulated_time_sec+run_elapsed_sec;
    j["search_status"]=run.status;
    j["search_complete"]=run.search_complete;
    j["frontier_exhausted"]=run.frontier_exhausted;
    j["coverage_incomplete"]=run.coverage_incomplete;
    j["retry_rounds"]=(int64_t)run.retry_rounds;
    j["config"]=config_to_json(cfg);
    j["statistics"]=stats_to_json(stats);
    j["seed"]=(int64_t)cfg.seed;
    Json sols(Json::Array{});int idx=1;for(auto&s:run.solutions)sols.push_back(solution_to_json(pb,s,idx++));j["solutions"]=sols;
    Json loc(Json::Array{});for(auto&s:run.local_states)loc.push_back(state_to_json(pb,s,false));j["local_states"]=loc;
    Json pbs(Json::Array{});
    for(int p=0;p<3;++p){if(run.phase_boundaries[p].empty())continue;Json e(Json::Object{});e["phase"]=p;Json ss(Json::Array{});for(auto&s:run.phase_boundaries[p])ss.push_back(state_to_json(pb,s,false));e["states"]=ss;pbs.push_back(e);}
    j["phase_boundaries"]=pbs;
    j["open_layer_active"]=run.open_active;
    if(run.open_active){
        Json ps(Json::Array{});for(auto&s:run.open_parents)ps.push_back(state_to_json(pb,s,false));j["open_parents"]=ps;
        Json cs(Json::Array{});for(auto&s:run.open_children)cs.push_back(state_to_json(pb,s,false));j["open_children"]=cs;
    } else {
        Json fs(Json::Array{});for(auto&s:run.frontier)fs.push_back(state_to_json(pb,s,false));j["frontier"]=fs;
    }
    vector<string> keys=registry.all_keys();
    j["visited_key_count"]=(int64_t)keys.size();
    j["visited_keys_base64"]=encode_visited_bytes(registry);
    j["notes"]="A checkpoint uses full canonical visited keys, phase-boundary state snapshots, and open-layer parents/children. No completed work is intentionally discarded.";
    write_text_atomic(fn,json_dump(j,1));
}
static vector<State> parse_state_array(const Problem&pb,const Json&arr,string&why){
    vector<State> out;if(!arr.is_arr())return out;
    for(auto&j:arr.a()){State s;if(!state_from_json(pb,j,s,why))return {};out.push_back(move(s));}return out;
}

static bool same_phase(const vector<State>&v,int&phase){
    if(v.empty())return false;phase=v[0].phase;for(auto&s:v)if(s.phase!=phase)return false;return true;
}
static size_t estimate_run_memory(const SearchRunState&run,const VisitedRegistry&reg){
    size_t n=reg.memory_bytes();
    n+=vector_states_bytes(run.frontier)+vector_states_bytes(run.local_states);
    if(run.open_active)n+=vector_states_bytes(run.open_parents)+vector_states_bytes(run.open_children);
    for(auto&v:run.phase_boundaries)n+=vector_states_bytes(v);
    for(auto&s:run.solutions)n+=s.witness.size()*40+s.key.size()+128;
    return n;
}
static string stop_status_for_budget(const SearchBudget&budget){
    if(budget.max_expansions>0&&budget.expansion_slots.load()>=budget.max_expansions)return "max_expansions_reached";
    if(budget.time_expired())return "time_limit_reached";
    return "canceled";
}
static bool run_coverage_incomplete(const Stats&stats){
    return stats.beamDiscards.load(memory_order_relaxed)>0 ||
           stats.candidateTruncations.load(memory_order_relaxed)>0 ||
           stats.coverageIncompleteFailures.load(memory_order_relaxed)>0 ||
           stats.canceledExpansions.load(memory_order_relaxed)>0;
}
static void finish_empty_frontier(SearchRunState&run,const Stats&stats){
    run.frontier_exhausted=true;
    run.coverage_incomplete=run_coverage_incomplete(stats);
    if(run.solutions.empty()){
        run.status=run.coverage_incomplete
            ?"heuristic_frontier_exhausted_incomplete_coverage"
            :"heuristic_exhausted_no_solution";
    }else{
        run.status=run.coverage_incomplete
            ?"solutions_found_heuristic_frontier_exhausted_incomplete_coverage"
            :"solutions_found_heuristic_exhausted";
    }
    // A beam-limited frontier becoming empty is not global completeness when
    // states were discarded or candidate/probe budgets were truncated.
    run.search_complete=!run.coverage_incomplete;
    run.frontier.clear();
}
static void run_search(Problem&pb,SearchConfig&cfg,SearchBudget&budget,VisitedRegistry&visited,Stats&stats,SearchRunState&run,const string&checkpointPath,bool checkpointEnabled){
    unordered_set<string> solutionSeen;for(auto&s:run.solutions)solutionSeen.insert(s.key);
    vector<State> front = run.open_active?run.open_parents:run.frontier;
    vector<State> carry = run.open_active?run.open_children:vector<State>{};
    run.open_active=false;run.open_parents.clear();run.open_children.clear();
    auto save_state=[&](bool open){
        if(!checkpointEnabled)return;
        run.open_active=open;
        ScopedNsTimer timer(stats.checkpointIoNs);
        save_checkpoint_file(checkpointPath,pb,cfg,stats,visited,run,budget.elapsed());
    };
    auto update_peak=[&](){
        size_t m=estimate_run_memory(run,visited);
        size_t prev=stats.peakMemoryBytes.load(memory_order_relaxed);
        while(m>prev&&!stats.peakMemoryBytes.compare_exchange_weak(prev,m,memory_order_relaxed)){}
        return m;
    };
    auto update_local=[&](vector<State>&nonComplete){
        vector<State> all;all.reserve(run.local_states.size()+nonComplete.size());
        for(auto&s:run.local_states)if(!state_complete(s))all.push_back(s);
        for(auto&s:nonComplete)if(!state_complete(s))all.push_back(s);
        run.local_states=select_states_diverse(move(all),cfg.max_local_states,max((size_t)1,cfg.max_states_per_height_bucket));
    };
    auto add_solution=[&](const State&s){
        if(!state_complete(s))return;
        if(run.solutions.size()>=cfg.max_solutions)return;
        if(solutionSeen.count(s.key))return;
        Solution sol;string why;
        if(!verify_solution(pb,s.witness,cfg,sol,why)){
            stats.solutionVerificationFailures.fetch_add(1,memory_order_relaxed);
            return;
        }
        sol.key=s.key;solutionSeen.insert(s.key);run.solutions.push_back(move(sol));
        stats.solutionCandidates.fetch_add(1,memory_order_relaxed);
    };
    if(front.empty()){
        if(carry.empty()){
            finish_empty_frontier(run,stats);
            if(checkpointEnabled)save_state(false);
            return;
        }
        front=move(carry);carry.clear();
    }
    int phase=front[0].phase;
    if(run.phase_boundaries[(size_t)phase].empty()&&carry.empty())run.phase_boundaries[(size_t)phase]=front;
    size_t layers=0;
    size_t layerCounter=0;
    {lock_guard<mutex> lk(stats.detailMutex);layerCounter=stats.layerStats.size();}
    while(!front.empty()){
        if(budget.expired()){
            run.status=stop_status_for_budget(budget);run.search_complete=false;
            if(!carry.empty()){run.open_parents=front;run.open_children=carry;save_state(true);}
            else {run.frontier=front;save_state(false);}
            update_peak();return;
        }
        int currentPhase=0;bool uniform=same_phase(front,currentPhase);
        if(!uniform){
            // This should be unreachable under depth-synchronous expansion; keep the
            // most advanced group rather than silently mixing incomparable phases.
            sort(front.begin(),front.end(),[](const State&a,const State&b){return a.phase>b.phase;});
            int top=front[0].phase;vector<State> keep;for(auto&s:front)if(s.phase==top)keep.push_back(move(s));front=move(keep);currentPhase=top;
        }
        if(run.phase_boundaries[(size_t)currentPhase].empty()&&carry.empty())run.phase_boundaries[(size_t)currentPhase]=front;
        const size_t layerParentCount=front.size();
        const int layerParentDepth=front.empty()?-1:(int)front[0].placements.size();
        const size_t layerExpandedBefore=stats.nodesExpanded.load(memory_order_relaxed);
        const size_t layerCarryCount=carry.size();
        const double layerStartElapsed=budget.elapsed();
        auto layerStart=chrono::steady_clock::now();
        LayerResult lr=expand_layer(pb,front,cfg,budget,visited,stats);
        vector<State> all;all.reserve(carry.size()+lr.children.size()+front.size());
        for(auto&s:carry)all.push_back(move(s));carry.clear();
        for(auto&s:lr.children)all.push_back(move(s));
        vector<State> nonComplete;
        for(auto&s:all){if(state_complete(s))add_solution(s);else nonComplete.push_back(move(s));}
        update_local(nonComplete);
        auto recordLayer=[&](size_t beamInput,size_t beamKept,size_t beamDiscarded,size_t openChildrenCount){
            LayerRunStat ls;
            ls.layer_index=++layerCounter;ls.parent_depth=layerParentDepth;ls.phase=currentPhase;
            ls.parents=layerParentCount;ls.children_generated=layerCarryCount+lr.children.size();
            ls.pending_parents=lr.pending.size();ls.open_children=openChildrenCount;
            ls.expanded_nodes_delta=stats.nodesExpanded.load(memory_order_relaxed)-layerExpandedBefore;
            ls.beam_input=beamInput;ls.beam_kept=beamKept;ls.beam_discards=beamDiscarded;
            ls.layer_completed=lr.all_completed;ls.start_elapsed_sec=layerStartElapsed;
            ls.wall_sec=chrono::duration<double>(chrono::steady_clock::now()-layerStart).count();
            stats.recordLayerStat(ls);
        };
        if(run.solutions.size()>=cfg.max_solutions){
            run.status="solution_limit_reached";run.search_complete=false;
            if(!lr.all_completed){
                recordLayer(nonComplete.size(),0,0,nonComplete.size());
                run.open_parents=lr.pending;run.open_children=nonComplete;save_state(true);
            } else {
                size_t before=nonComplete.size();{ScopedNsTimer timer(stats.beamSelectionNs);run.frontier=select_states_diverse(move(nonComplete),cfg.beam_width,max((size_t)1,cfg.max_states_per_height_bucket));}
                size_t discarded=before>run.frontier.size()?before-run.frontier.size():0;
                if(discarded)stats.beamDiscards.fetch_add(discarded);
                recordLayer(before,run.frontier.size(),discarded,before);
                save_state(false);
            }
            update_peak();return;
        }
        if(!lr.all_completed){
            recordLayer(nonComplete.size(),0,0,nonComplete.size());
            run.open_parents=lr.pending;run.open_children=nonComplete;
            run.status=stop_status_for_budget(budget);run.search_complete=false;
            save_state(true);update_peak();return;
        }
        size_t beamInputCount=nonComplete.size();
        size_t openChildrenCount=nonComplete.size();
        vector<State> beam;
        { ScopedNsTimer timer(stats.beamSelectionNs); beam=select_states_diverse(move(nonComplete),cfg.beam_width,max((size_t)1,cfg.max_states_per_height_bucket)); }
        size_t layerBeamDiscarded=beamInputCount>beam.size()?beamInputCount-beam.size():0;
        if(layerBeamDiscarded)stats.beamDiscards.fetch_add(layerBeamDiscarded);
        recordLayer(beamInputCount,beam.size(),layerBeamDiscarded,openChildrenCount);
        {size_t pf=stats.peakFrontier.load(memory_order_relaxed);while(beam.size()>pf&&!stats.peakFrontier.compare_exchange_weak(pf,beam.size(),memory_order_relaxed)){}}
        int nextPhase=0;bool nextUniform=same_phase(beam,nextPhase);
        if(nextUniform&&!beam.empty()&&nextPhase>currentPhase)run.phase_boundaries[(size_t)nextPhase]=beam;
        run.frontier=beam;run.open_active=false;run.open_parents.clear();run.open_children.clear();
        ++layers;
        size_t mem=update_peak();
        if(checkpointEnabled&&(layers%cfg.checkpoint_every_layers==0))save_state(false);
        if(mem>cfg.memory_budget_mb*1024ULL*1024ULL){
            run.frontier=beam;save_state(false);run.status="memory_limit_checkpoint_saved";run.search_complete=false;update_peak();return;
        }
        if(budget.expired()){
            run.frontier=beam;save_state(false);run.status=stop_status_for_budget(budget);run.search_complete=false;update_peak();return;
        }
        if(beam.empty()){
            if(cfg.retry_on_exhaustion&&run.solutions.empty()&&!budget.expired()&&
               run.retry_rounds<cfg.retry_limit&&run_coverage_incomplete(stats)&&!front.empty()){
                ++run.retry_rounds;
                auto grow=[&](size_t v,size_t cap)->size_t{
                    double scaled=(double)v*cfg.retry_scale;
                    size_t n=(size_t)max<long long>(1,(long long)llround(scaled));
                    if(n<v+1)n=v+1;
                    return min(cap,n);
                };
                cfg.beam_width=grow(cfg.beam_width,512);
                cfg.max_candidates_per_state=grow(cfg.max_candidates_per_state,1024);
                cfg.probe_candidates=grow(cfg.probe_candidates,512);
                cfg.probe_attempt_budget=grow(cfg.probe_attempt_budget,4000000);
                cfg.expansion_attempt_budget=grow(cfg.expansion_attempt_budget,8000000);
                cfg.max_local_states=grow(cfg.max_local_states,256);
                cfg.max_states_per_height_bucket=grow(cfg.max_states_per_height_bucket,16);
                // After the first rescue, stop starving later types from the
                // shortlist and allow a bounded multi-type branch to test
                // different contact/type orders under the shared budget.
                cfg.probe_shortlist=0;
                if(run.retry_rounds>=2){
                    cfg.multi_type_branch=true;
                    cfg.max_type_branches=max<size_t>(2,cfg.max_type_branches);
                }
                if(cfg.retry_restart_from_root){
                    // A new larger-beam pass can reach states that were pruned
                    // in the previous pass; the visited registry is pass-local.
                    visited.clear();
                    State start=make_start_state(pb);
                    visited.try_register(start.key,start.hash);
                    front.clear();front.push_back(start);
                    carry.clear();
                    run.open_active=false;run.open_parents.clear();run.open_children.clear();
                    run.frontier=front;
                    for(auto&v:run.phase_boundaries)v.clear();
                    run.phase_boundaries[(size_t)start.phase].push_back(start);
                    run.frontier_exhausted=false;run.coverage_incomplete=false;
                    run.status="restarting_search_with_larger_budget";
                    if(checkpointEnabled)save_state(false);
                } else {
                    run.status="retrying_frontier_exhaustion";
                    // Checkpoint the parent states that will be retried, so an
                    // interrupted rescue can resume the same work.
                    if(checkpointEnabled){run.frontier=front;save_state(false);}
                }
                continue;
            }
            finish_empty_frontier(run,stats);
            save_state(false);update_peak();return;
        }
        front=move(beam);
        int ph=front[0].phase;
        if(run.phase_boundaries[(size_t)ph].empty())run.phase_boundaries[(size_t)ph]=front;
    }
    finish_empty_frontier(run,stats);
    save_state(false);update_peak();
}

// ---------------------------------------------------------------------------
// Self-tests (also exposed as --selftest)
// ---------------------------------------------------------------------------
static Json curve_geometry_stats(const Problem& pb) {
    size_t profiles=0, arc_profiles=0, lines=0, arcs=0, forms=0;
    double max_fit_error=0.0;
    for (const auto& part : pb.parts) {
        for (const auto& version : part.versions) {
            if (version.shape.base_poly.curve) {
                ++profiles;
                if (version.shape.base_poly.curve->has_arcs()) ++arc_profiles;
                for (const auto& e : version.shape.base_poly.curve->outer.edges) {
                    if (e.is_line()) ++lines; else ++arcs;
                }
                for (const auto& h : version.shape.base_poly.curve->holes)
                    for (const auto& e : h.edges) { if (e.is_line()) ++lines; else ++arcs; }
                max_fit_error=max(max_fit_error,version.shape.base_poly.curve->max_error_mm);
            }
            for (const auto& o : version.orientations) {
                if (!o.footprint.curve) continue;
                ++forms;
                if (o.footprint.curve->has_arcs()) ++arc_profiles;
                for (const auto& e : o.footprint.curve->outer.edges) {
                    if (e.is_line()) ++lines; else ++arcs;
                }
                for (const auto& h : o.footprint.curve->holes)
                    for (const auto& e : h.edges) { if (e.is_line()) ++lines; else ++arcs; }
                max_fit_error=max(max_fit_error,o.footprint.curve->max_error_mm);
            }
        }
    }
    return Json(Json::Object{
        {"authoritative_representation","line_and_circular_arc_profile/v1"},
        {"profile_forms",static_cast<int64_t>(forms)},
        {"source_profiles",static_cast<int64_t>(profiles)},
        {"profiles_with_arcs",static_cast<int64_t>(arc_profiles)},
        {"line_edges",static_cast<int64_t>(lines)},
        {"arc_edges",static_cast<int64_t>(arcs)},
        {"derived_mesh_tolerance_mm",g_curve_mesh_tolerance_mm},
        {"max_fit_error_mm",max_fit_error},
        {"derived_point_cache_authoritative",false},
        {"line_only_optional_backends",Json::Array{
            "gpu_validation","polynomial_collision",
            "largest_remaining_cavity_exact_prune","box_aabb_lookahead_prune"}},
    });
}

static Problem parse_problem_text(const string&txt){Json j=JsonParser(txt).parse();return parse_problem(j,"<selftest>");}
static int find_orientation(const Problem&pb,int ti,double w,double d,double h){
    const auto&pt=pb.parts[ti];for(size_t vi=0;vi<pt.versions.size();++vi){if(!pt.versions[vi].capacity_valid)continue;for(size_t oi=0;oi<pt.versions[vi].orientations.size();++oi){const auto&o=pt.versions[vi].orientations[oi];if(fabs(o.bboxW-w)<1e-5&&fabs(o.bboxD-d)<1e-5&&fabs(o.height-h)<1e-5)return (int)oi;}}return -1;
}
namespace face_tiling { Json candidate_backend_selftest(const Problem& problem); }
static Json run_selftests(){
    Json results(Json::Array{});
    auto add=[&](const string&name,bool pass,const string&detail){Json j(Json::Object{});j["name"]=name;j["passed"]=pass;j["detail"]=detail;results.push_back(j);};
    auto fastEqualsReference=[&](const Problem&p,const State&st,const Placement&pl,const SearchConfig&cfg,bool&fastOut){
        CollisionAabbGrid cache;cache.build(p,st);
        ContactFastResult fr;bool fast=evaluate_contacts_fast(p,pl,st.placements,cfg,&cache,&fr);
        bool slow=evaluate_contacts(p,pl,st.placements,cfg).satisfied;
        fastOut=fast;
        return !fr.usedFallback&&fast==slow;
    };
    try{
        string txt=R"JSON({"input_version":"selftest","box":{"inner_size_mm":[100,100,40],"max_lid_mm":10},"parts":[
            {"id":"A","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}},
            {"id":"B","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}}],
            "search":{"angle_step_deg":90,"time_budget_sec":1,"beam_width":8}})JSON";
        Problem pb=parse_problem_text(txt);
        int oa=find_orientation(pb,0,20,20,10),ob=find_orientation(pb,1,20,20,10);
        Placement pa{0,0,oa,0,0,0},pbpl{1,0,ob,mm2um(20),0,0};
        State s1=state_from_witness(pb,{pa,pbpl});State s2=state_from_witness(pb,{pbpl,pa});
        add("A/B placement history is canonicalized to the same state",s1.key==s2.key,"keys equal="+string(s1.key==s2.key?"yes":"no"));
        string txt3=R"JSON({"input_version":"selftest","box":{"inner_size_mm":[100,100,40],"max_lid_mm":10},"parts":[{"id":"C","quantity":2,"phase":"public_board","geometry":{"type":"box","size_mm":[12,10,10]}}],"search":{"angle_step_deg":90,"time_budget_sec":1,"beam_width":8}})JSON";
        Problem pb3=parse_problem_text(txt3);int oc=find_orientation(pb3,0,12,10,10);
        Placement c1{0,0,oc,0,0,0},c2{0,0,oc,mm2um(20),0,0};
        State csa=state_from_witness(pb3,{c1,c2});State csb=state_from_witness(pb3,{c2,c1});
        add("interchangeable quantity does not create per-instance IDs",csa.key==csb.key,"canonical state uses type+remaining count");
        // Contact tests using the single-part box problem.
        int o20=find_orientation(pb,0,20,20,10);
        Placement floorOnly{0,0,o20,mm2um(10),mm2um(10),0};
        auto rFloor=evaluate_contacts(pb,floorOnly,{},pb.cfg);
        add("two points on the same target face do NOT satisfy the two-face rule",!rFloor.satisfied,"unique target faces="+to_string(rFloor.uniqueFaces));
        Placement corner{0,0,o20,0,0,0};
        auto rCorner=evaluate_contacts(pb,corner,{},pb.cfg);
        add("two different target faces satisfy the contact rule",rCorner.satisfied,"unique target faces="+to_string(rCorner.uniqueFaces)+", points="+to_string(rCorner.uniquePoints));
        add("exactly 10 mm lid is allowed and >10 mm is pruned",height_allowed(pb,pb.boxH+10.0)&&!height_allowed(pb,pb.boxH+10.001),"hard cap is "+fmt_num(pb.max_lid_mm)+" mm");
        Placement suspended{0,0,o20,0,0,mm2um(10)};
        auto rSusp=evaluate_contacts(pb,suspended,{},pb.cfg);
        add("no-gravity suspended placement can satisfy two-wall contact",rSusp.satisfied,"z=10 mm, contact faces="+to_string(rSusp.uniqueFaces));
        // Concave / hole test.
        string txtHole=R"JSON({"input_version":"selftest","box":{"inner_size_mm":[100,100,40],"max_lid_mm":10},"parts":[
          {"id":"frame","quantity":1,"phase":"public_board","geometry":{"type":"polygon_extrusion","outer":[[0,0],[60,0],[60,60],[0,60]],"holes":[[[10,10],[10,50],[50,50],[50,10]]],"height_mm":10}},
          {"id":"fill","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[40,40,10]}}],
          "search":{"angle_step_deg":90,"time_budget_sec":2,"beam_width":8,"max_candidates_per_state":4000,"probe_candidates":4000}})JSON";
        Problem pbh=parse_problem_text(txtHole);int of=find_orientation(pbh,0,60,60,10);int ofill=find_orientation(pbh,1,40,40,10);
        State start=make_start_state(pbh);Placement fp{0,0,of,0,0,0};State stateWithFrame=make_child_state(pbh,start,fp);
        SearchBudget bt(2.0,0);Stats st;GenResult gr=generate_candidates(pbh,stateWithFrame,1,4000,pbh.cfg,bt,st,false);
        bool foundInHole=false; double ax=0,ay=0;
        for(auto&c:gr.candidates){double x=um2mm(c.x_um),y=um2mm(c.y_um);if(fabs(x-10)<1e-4&&fabs(y-10)<1e-4){foundInHole=true;ax=x;ay=y;break;}}
        Poly frameWorld=world_footprint(oriented_of(pbh,fp),fp);Poly fillWorld; bool actualColl=false;
        if(foundInHole){Placement inHole{1,0,ofill,mm2um(10),mm2um(10),0};fillWorld=world_footprint(oriented_of(pbh,inHole),inHole);actualColl=footprint_overlap_positive(frameWorld,fillWorld,1e-7);}
        add("concave/hole geometry uses real contour (not only AABB)",foundInHole&&!actualColl,"found candidate in hole="+string(foundInHole?"yes":"no")+", actual collision="+string(actualColl?"yes":"no")+", at="+fmt_num(ax)+","+fmt_num(ay));
        bool unsupported=false;string umsg;
        try{parse_problem_text(R"JSON({"box":{"inner_size_mm":[10,10,10]},"parts":[{"id":"m","quantity":1,"phase":"public_board","geometry":{"type":"mesh","triangles":[]}}]})JSON");}
        catch(const runtime_error&e){unsupported=string(e.what()).find("UNSUPPORTED")==0;umsg=e.what();}
        add("unsupported geometry is an explicit error",unsupported,umsg);
        // Export affine must describe exactly the same geometry and bbox as the solver.
        bool xformOk=true;double worstXform=0;
        for(auto&o:pb.parts[0].versions[0].orientations){
            Vec3 lo{1e300,1e300,1e300},hi{-1e300,-1e300,-1e300};
            const auto&shape=pb.parts[0].versions[0].shape;
            auto scan=[&](const vector<Vec2>&c,double z){for(auto&q:c){Vec3 v=mat_apply(o.transform,{q.x,q.y,z});lo.x=min(lo.x,v.x);lo.y=min(lo.y,v.y);lo.z=min(lo.z,v.z);hi.x=max(hi.x,v.x);hi.y=max(hi.y,v.y);hi.z=max(hi.z,v.z);}};
            scan(shape.base_poly.outer,0);scan(shape.base_poly.outer,shape.height);
            for(auto&h:shape.base_poly.holes){scan(h,0);scan(h,shape.height);}
            double e=max({fabs(lo.x),fabs(lo.y),fabs(lo.z),fabs(hi.x-o.bboxW),fabs(hi.y-o.bboxD),fabs(hi.z-o.height)});
            worstXform=max(worstXform,e);
            if(e>1e-6)xformOk=false;
        }
        add("export affine matches solver geometry and Z range",xformOk,"worst bbox mismatch="+fmt_num(worstXform)+" mm");
        string areaBase=R"JSON({"box":{"inner_size_mm":[100,100,50]},"search":{"angle_step_deg":90},"parts":[{"id":"t","quantity":1,"phase":"fixed_box","geometry":GMARKER}]})JSON";
        auto orient_count=[&](const string&geom)->size_t{
            string txt=areaBase; size_t pos=txt.find("GMARKER");txt.replace(pos,7,geom);
            Problem p=parse_problem_text(txt);return p.parts.empty()?0:p.parts[0].versions[0].orientations.size();
        };
        size_t n3=orient_count(R"({"type":"box","size_mm":[3,3,3]})");
        size_t n100=orient_count(R"({"type":"box","size_mm":[10,10,10]})");
        size_t n101=orient_count(R"({"type":"box","size_mm":[10,10.1,10]})");
        size_t np100=orient_count(R"({"type":"polygon_extrusion","outer":[[0,0],[12,0],[12,12],[0,12]],"holes":[[[2,0.5],[6,0.5],[6,11.5],[2,11.5]]],"height_mm":3})");
        size_t np104=orient_count(R"({"type":"polygon_extrusion","outer":[[0,0],[12,0],[12,12],[0,12]],"holes":[[[2,1],[6,1],[6,11],[2,11]]],"height_mm":3})");
        bool areaOk=(n3==0&&n100==0&&n101>0&&np100==0&&np104>0);
        add("down-face area filter is strict >100 mm^2 and subtracts holes",areaOk,
            "3x3x3="+to_string(n3)+", 10x10x10="+to_string(n100)+", 10x10.1x10="+to_string(n101)+", polygon-hole-area-100="+to_string(np100)+", polygon-hole-area-104="+to_string(np104));

        // Probe/full parity: for the same state/config/cap, probe generation must
        // return exactly the same candidate set as full generation.
        auto pb2=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,40]},"parts":[{"id":"one","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}}],"search":{"angle_step_deg":90,"probe_candidates":8}})JSON");
        State st2=make_start_state(pb2);
        SearchBudget b1(10,0),b2(10,0);Stats stA,stB;
        GenResult gp=generate_candidates(pb2,st2,0,8,pb2.cfg,b1,stA,true);
        GenResult gf=generate_candidates(pb2,st2,0,8,pb2.cfg,b2,stB,false);
        auto candKey=[](const vector<Placement>&v){vector<string> k;for(auto&p:v)k.push_back(to_string(p.type)+"|"+to_string(p.version)+"|"+to_string(p.orient)+"|"+to_string(p.x_um)+"|"+to_string(p.y_um)+"|"+to_string(p.z_um));sort(k.begin(),k.end());return k;};
        auto kp=candKey(gp.candidates),kf=candKey(gf.candidates);
        add("probe and full candidate generation agree for same state/config/cap",kp==kf&&!kp.empty(),
            "probe="+to_string(gp.candidates.size())+", full="+to_string(gf.candidates.size())+", identical="+string(kp==kf?"yes":"no"));

        // State-local candidate generation: two different obstacle states must not
        // share candidate conclusions.
        auto pbs=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,40]},"parts":[{"id":"obstacle","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}},{"id":"target","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[12,10,10]}}],"search":{"angle_step_deg":90,"probe_candidates":8}})JSON");
        int obsOrient=find_orientation(pbs,0,20,20,10);State ss=make_start_state(pbs);
        Placement obsA{0,0,obsOrient,0,0,0};Placement obsB{0,0,obsOrient,mm2um(40),0,0};
        State stateA=make_child_state(pbs,ss,obsA);State stateB=make_child_state(pbs,ss,obsB);
        SearchBudget b3(10,0);Stats st3;GenResult gA=generate_candidates(pbs,stateA,1,8,pbs.cfg,b3,st3,false);
        SearchBudget b4(10,0);Stats st4;GenResult gB=generate_candidates(pbs,stateB,1,8,pbs.cfg,b4,st4,false);
        auto keyA=candKey(gA.candidates),keyB=candKey(gB.candidates);
        bool stateSpecific=!keyA.empty()&&!keyB.empty()&&keyA!=keyB;
        add("different local states do not share candidate conclusions",stateSpecific,
            "stateA candidates="+to_string(keyA.size())+", stateB candidates="+to_string(keyB.size())+", identical="+string(keyA==keyB?"yes":"no"));

        // Selected probe candidates are reused as expansion candidates.  Also
        // require per-version/per-orientation truncation accounting.
        auto pbd=parse_problem_text(R"JSON({"box":{"inner_size_mm":[120,100,50]},"parts":[{"id":"multi","quantity":1,"phase":"public_board","versions":[{"id":"v1","geometry":{"type":"box","size_mm":[20,20,10]}},{"id":"v2","geometry":{"type":"box","size_mm":[18,18,10]}}],"angles_deg":[0,90]}],"search":{"angle_step_deg":90,"probe_candidates":8,"probe_shortlist":1}})JSON");
        State sd=make_start_state(pbd);SearchConfig cd=pbd.cfg;cd.probe_shortlist=1;cd.probe_candidates=8;cd.max_candidates_per_state=12;
        SearchBudget bd(10,0);Stats stdiag;VisitedRegistry regdiag;regdiag.try_register(sd.key,sd.hash);
        auto er=expand_one_state(pbd,sd,cd,bd,regdiag,stdiag);
        size_t orientAcceptedCount=0,orientTruncCount=0;{lock_guard<mutex> lk(stdiag.detailMutex);orientAcceptedCount=stdiag.orientationAccepted.size();orientTruncCount=stdiag.orientationTruncations.size();}
        bool reuseOk=!(er.children.empty())&&stdiag.reusedProbeAttempts.load()>0&&stdiag.reusedProbeCandidates.load()>0&&stdiag.candidateAttempts.load()==0&&orientAcceptedCount>0&&orientTruncCount>0;
        add("selected probe candidates are reused; version/orientation truncation is recorded",reuseOk,
            "children="+to_string(er.children.size())+", reused attempts="+to_string(stdiag.reusedProbeAttempts.load())+", full attempts="+to_string(stdiag.candidateAttempts.load())+", orientation records="+to_string(orientAcceptedCount)+"/"+to_string(orientTruncCount));

        // Diversity under a tight cap: use both versions and more than one orientation.
        SearchBudget bdiv(10,0);Stats stdiv;GenResult gdiv=generate_candidates(pbd,sd,0,8,pbd.cfg,bdiv,stdiv,true);
        set<int> vers,orients;for(auto&p:gdiv.candidates){vers.insert(p.version);orients.insert(p.orient);}
        bool divOk=vers.size()>=2&&orients.size()>=2;
        add("tight candidate cap preserves version and orientation diversity",divOk,
            "candidates="+to_string(gdiv.candidates.size())+", versions="+to_string(vers.size())+", orientations="+to_string(orients.size()));

        auto pcap=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,50]},"parts":[{"id":"decl","quantity":1,"phase":"adjustable_box","adjustable":{"required_volume_ml":30.0,"min_inner_mm":[5,5,5],"wall_mm":1.0,"bottom_mm":1.0,"lid_mm":1.0},"versions":[{"id":"declared-good","geometry":{"type":"box","size_mm":[50,50,20]},"declared_capacity_ml":30.0,"declared_inner_size_mm":[10,10,5],"capacity_source":"unit-test declaration"},{"id":"declared-bad","geometry":{"type":"box","size_mm":[50,50,20]},"declared_capacity_ml":20.0}]}],"search":{"angle_step_deg":90}})JSON");
        bool goodOk=false,badOk=false;for(auto&v:pcap.parts[0].versions){if(v.shape.version_id=="declared-good")goodOk=v.capacity_valid;if(v.shape.version_id=="declared-bad")badOk=!v.capacity_valid&&v.capacity_reason.find("declared")!=string::npos;}
        add("declared adjustable capacity/inner dimensions override external-volume inference",goodOk&&badOk,
            "declared-good valid="+string(goodOk?"yes":"no")+", declared-bad rejected="+string(badOk?"yes":"no"));

        // Orientation fairness: with a narrow global attempt budget, every
        // group with a nonempty plan must get a real attempt before one group
        // can consume the budget.
        {
            State so=make_start_state(pb2);SearchConfig co=pb2.cfg;co.probe_attempt_budget=64;co.probe_candidates=6;
            SearchBudget bo(10,0);Stats sto;GenResult go=generate_candidates(pb2,so,0,6,co,bo,sto,true);
            size_t groups=0,attempted=0;set<int> acceptedOrients;set<int> attemptedOrients;
            if(go.context){groups=go.context->groups.size();for(auto&g:go.context->groups){if(g.attempts>0){++attempted;attemptedOrients.insert(g.oi);}if(g.accepted>0)acceptedOrients.insert(g.oi);}}
            bool fair=(groups>1&&attempted==groups&&acceptedOrients.size()>=2);
            add("narrow probe budget gives every fit orientation a real attempt",fair,
                "groups="+to_string(groups)+", attemptedGroups="+to_string(attempted)+", acceptedOrientations="+to_string(acceptedOrients.size()));
        }

        // Z fairness: a prior full-floor slab makes every z=0 target position
        // collide; the exact prior-top Z must still be tested and accepted.
        {
            auto pz=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,40]},"parts":[{"id":"slab","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[100,100,10]}},{"id":"target","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}}],"search":{"angle_step_deg":90,"probe_candidates":6,"probe_attempt_budget":128}})JSON");
            int slabOri=find_orientation(pz,0,100,100,10);State ss=make_start_state(pz);Placement slab{0,0,slabOri,0,0,0};State s2=make_child_state(pz,ss,slab);
            SearchConfig cz=pz.cfg;cz.probe_attempt_budget=128;SearchBudget bz(10,0);Stats stz;GenResult gz=generate_candidates(pz,s2,1,6,cz,bz,stz,true);
            bool topZ=false;for(auto&p:gz.candidates)if(fabs(um2mm(p.z_um)-10.0)<1e-6)topZ=true;
            bool zOk=topZ&&stz.zExactAttempts.load()>0;
            add("early-Z failures do not starve a later exact prior-top Z contact",zOk,
                "accepted_at_z10="+string(topZ?"yes":"no")+", exactZAttempts="+to_string(stz.zExactAttempts.load())+", sampleZAttempts="+to_string(stz.zSampleAttempts.load()));
        }

        // Expansion continuation: probe target 2, expansion target 8.  The same
        // context must continue rather than create only two children.
        {
            auto pc=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,40]},"parts":[{"id":"plate","quantity":1,"phase":"public_board","geometry":{"type":"polygon_extrusion","outer":[[0,0],[20,0],[20,20],[0,20]],"height_mm":5},"angles_deg":[0],"orientation_mode":"top_bottom","allow_flip":false}],"search":{"angle_step_deg":90,"probe_candidates":2,"probe_shortlist":1,"probe_attempt_budget":256,"expansion_attempt_budget":1024}})JSON");
            State sc=make_start_state(pc);SearchConfig cc=pc.cfg;cc.probe_candidates=2;cc.max_candidates_per_state=8;cc.probe_shortlist=1;cc.multi_type_branch=false;cc.probe_attempt_budget=256;cc.expansion_attempt_budget=1024;
            SearchBudget bc(10,0);Stats stc;VisitedRegistry rc;rc.try_register(sc.key,sc.hash);auto ec=expand_one_state(pc,sc,cc,bc,rc,stc);
            bool contOk=stc.reusedProbeCandidates.load()>=2&&stc.continuationAccepted.load()>0&&ec.children.size()>stc.reusedProbeCandidates.load()&&stc.fullGenerationCalls.load()==0;
            add("selected probe context continues to the larger expansion candidate budget",contOk,
                "reusedProbe="+to_string(stc.reusedProbeCandidates.load())+", continuationAccepted="+to_string(stc.continuationAccepted.load())+", children="+to_string(ec.children.size())+", fullGenerationCalls="+to_string(stc.fullGenerationCalls.load()));
        }

        // XY source quotas: many prior boxes create more exact alignments than
        // the small XY output cap. Corners and exact source candidates must both
        // survive the cap and the result must be de-duplicated.
        {
            auto pxy=parse_problem_text(R"JSON({"box":{"inner_size_mm":[200,200,40]},"parts":[{"id":"obs","quantity":10,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}},{"id":"target","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[12,10,10]}}],"search":{"angle_step_deg":90}})JSON");
            int oo=find_orientation(pxy,0,20,20,10);vector<Placement> obs;int k=0;for(int ix=0;ix<5;++ix)for(int iy=0;iy<2;++iy){Placement p{0,0,oo,mm2um(20+ix*30),mm2um(20+iy*35),0};obs.push_back(p);++k;}
            State sx=state_from_witness(pxy,obs);const auto&ox=pxy.parts[1].versions[0].orientations[0];SearchBudget bx(10,0);GenCounters cntx;XYSet xs=make_xy_candidates(pxy,sx,ox,pxy.cfg,bx,16,cntx);
            set<int> srcs;unordered_set<uint64_t> uniq;bool boundsOk=true;for(auto&q:xs.points){srcs.insert(q.source);if(q.x<-1e-6||q.y<-1e-6||q.x>200-ox.bboxW+1e-6||q.y>200-ox.bboxD+1e-6)boundsOk=false;uint64_t kk=((uint64_t)(uint32_t)mm2um(q.x)<<32)|(uint32_t)mm2um(q.y);if(!uniq.insert(kk).second)boundsOk=false;}
            bool xyOk=xs.points.size()<=16&&srcs.count(0)&&srcs.count(1)&&boundsOk&&(xs.generated[1]>16)&&(xs.overallTruncated||xs.truncated[1]);
            add("XY source quotas keep corners/exact alignments under a tight cap",xyOk,
                "points="+to_string(xs.points.size())+", corner+exact="+string(srcs.count(0)&&srcs.count(1)?"yes":"no")+", exactGenerated="+to_string(xs.generated[1])+", overallTruncated="+string(xs.overallTruncated?"yes":"no"));
        }

        // Bounded multi-type branching: single-type mode expands one type;
        // two-type mode must include contact-valid children of both types under
        // the same shared node candidate budget.
        {
            auto pm=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,40]},"parts":[{"id":"A","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}},{"id":"B","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[15,15,10]}}],"search":{"angle_step_deg":90,"probe_candidates":4,"probe_shortlist":2,"max_candidates_per_state":12,"probe_attempt_budget":256,"expansion_attempt_budget":512}})JSON");
            auto runExpand=[&](bool multi){SearchConfig cc=pm.cfg;cc.probe_shortlist=2;cc.probe_candidates=4;cc.max_candidates_per_state=12;cc.multi_type_branch=multi;cc.max_type_branches=2;cc.probe_attempt_budget=256;cc.expansion_attempt_budget=512;State s0=make_start_state(pm);SearchBudget b(10,0);Stats st;VisitedRegistry reg;reg.try_register(s0.key,s0.hash);auto er=expand_one_state(pm,s0,cc,b,reg,st);set<int> types;for(auto&c:er.children)if(!c.placements.empty())types.insert(c.placements[0].type);return pair<set<int>,size_t>{types,er.children.size()};};
            auto one=runExpand(false),two=runExpand(true);
            bool multiOk=one.first.size()==1&&two.first.size()>=2&&two.second<=12;
            add("bounded multi-type branching expands a second contact-valid type under shared budget",multiOk,
                "singleTypes="+to_string(one.first.size())+", multiTypes="+to_string(two.first.size())+", multiChildren="+to_string(two.second));
        }

        // Insertion order can change contact feasibility even when the final
        // geometry is identical.  A's floor/wall placement supports B, while B
        // at the same position is suspended with only one target face; a search
        // that only expands the small-candidate A branch cannot discover the
        // valid B-then-A ordering through that child.
        {
            auto po=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,40]},"parts":[{"id":"A","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}},{"id":"B","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[20,20,10]}}],"search":{"angle_step_deg":90}})JSON");
            int oa=find_orientation(po,0,20,20,10),ob=find_orientation(po,1,20,20,10);
            Placement A{0,0,oa,0,0,0};
            Placement B{1,0,ob,mm2um(10),0,mm2um(10)};
            auto bAfterA=evaluate_contacts(po,B,{A},po.cfg);
            auto bFirst=evaluate_contacts(po,B,{},po.cfg);
            bool orderMatters=bAfterA.satisfied&&!bFirst.satisfied;
            add("manual pair shows type/insertion order changes contact feasibility",orderMatters,
                "B_after_A_valid="+string(bAfterA.satisfied?"yes":"no")+", B_first_valid="+string(bFirst.satisfied?"yes":"no")+
                ", B_after_A_faces="+to_string(bAfterA.uniqueFaces)+", B_first_faces="+to_string(bFirst.uniqueFaces));
        }

        // Exact and sampled Z plans are separate queues.  The only valid point
        // is on the fifth XY and at a non-integer exact prior-top Z (2.5 mm).
        // The first four exact XY points touch only the prior slab's top face;
        // sampling at 2.75 mm is not in contact with the slab.  A scheduler
        // that switches permanently to sampled Z after four exact XY destroys
        // the valid fifth exact combination.
        {
            auto pz5=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,40]},"parts":[
                {"id":"slab","quantity":1,"phase":"public_board","geometry":{"type":"box","size_mm":[100,100,2.5]}},
                {"id":"target","quantity":1,"phase":"public_board","geometry":{"type":"polygon_extrusion","outer":[[0,0],[20,0],[20,20],[0,20]],"height_mm":5},"angles_deg":[0],"orientation_mode":"top_bottom","allow_flip":false}],
                "search":{"angle_step_deg":90}})JSON");
            int oslab=find_orientation(pz5,0,100,100,2.5);
            State s0=make_start_state(pz5);Placement slab{0,0,oslab,0,0,0};State sw=make_child_state(pz5,s0,slab);
            auto ctx=make_context(pz5,sw,1);auto&g=ctx->groups.at(0);
            g.initialized=true;g.zExact={{2.5,true}};g.zSample={{2.75,false}};
            g.xys={{20,10,0},{30,10,0},{40,10,0},{50,10,0},{0,10,1}};
            SearchBudget b(10,0);advance_context(*ctx,pz5,sw,pz5.parts[1],1,1000,pz5.cfg,b);
            bool foundFifth=false;ContactReport fifthContact;
            for(auto&p:ctx->candidates){
                if(fabs(um2mm(p.x_um)-0.0)<1e-6&&fabs(um2mm(p.y_um)-10.0)<1e-6&&fabs(um2mm(p.z_um)-2.5)<1e-6){foundFifth=true;fifthContact=evaluate_contacts(pz5,p,sw.placements,pz5.cfg);}
            }
            bool exactZOk=foundFifth&&fifthContact.satisfied&&ctx->candidates.size()==1&&ctx->cnt.attempts==9&&!g.exhausted;
            add("fifth-or-later XY at non-integer exact Z is still detected",exactZOk,
                "accepted="+to_string(ctx->candidates.size())+", attempts="+to_string(ctx->cnt.attempts)+
                ", exactXYIndex="+to_string(g.exactXYIndex)+", found="+string(foundFifth?"yes":"no")+
                ", contactsValid="+string(fifthContact.satisfied?"yes":"no"));
        }

        // Probe budget exhaustion is per call.  The first probe attempt accepts
        // a valid corner; the continuation must keep using the existing cursors,
        // attempt the later rejected point, and accept the third point.  The
        // historical budgetExhausted flag remains true but must not stop the
        // fresh expansion budget after only one more attempt.
        {
            auto pc2=parse_problem_text(R"JSON({"box":{"inner_size_mm":[100,100,40]},"parts":[{"id":"plate","quantity":1,"phase":"public_board","geometry":{"type":"polygon_extrusion","outer":[[0,0],[20,0],[20,20],[0,20]],"height_mm":5},"angles_deg":[0],"orientation_mode":"top_bottom","allow_flip":false}],"search":{"angle_step_deg":90}})JSON");
            State sc2=make_start_state(pc2);auto ctx=make_context(pc2,sc2,0);auto&g=ctx->groups.at(0);
            g.initialized=true;g.zExact={{0,true}};g.zSample={};
            g.xys={{0,0,0},{10,10,0},{0,10,1}};
            SearchBudget b(10,0);Stats st;advance_context(*ctx,pc2,sc2,pc2.parts[0],20,1,pc2.cfg,b);
            size_t before=ctx->cnt.attempts;size_t beforeAccepted=ctx->candidates.size();
            continue_selected_context(*ctx,pc2,sc2,pc2.parts[0],20,pc2.cfg,b,st);
            size_t additional=ctx->cnt.attempts-before;
            bool laterAccepted=false;for(auto&p:ctx->candidates)if(fabs(um2mm(p.x_um)-0.0)<1e-6&&fabs(um2mm(p.y_um)-10.0)<1e-6)laterAccepted=true;
            bool contBudgetOk=before==1&&beforeAccepted==1&&additional>=2&&ctx->candidates.size()>=2&&laterAccepted&&ctx->budgetExhausted&&!ctx->lastCallBudgetExhausted&&g.exhausted;
            add("fresh continuation budget continues after probe attempt-cap truncation",contBudgetOk,
                "before="+to_string(before)+", additional="+to_string(additional)+", accepted="+to_string(ctx->candidates.size())+
                ", historicalBudgetFlag="+to_string((int)ctx->budgetExhausted)+", lastCallBudgetFlag="+to_string((int)ctx->lastCallBudgetExhausted)+
                ", groupExhausted="+to_string((int)g.exhausted));
        }

        // Fast contact path targeted equivalence cases.  These exercise the
        // proof accumulator and the real geometry path without using the corpus.
        {
            State empty=make_start_state(pb);
            Placement floorOnly{0,0,o20,mm2um(10),mm2um(10),0};
            bool f=false;
            bool sameFaceAgree=fastEqualsReference(pb,empty,floorOnly,pb.cfg,f);
            auto slowFloor=evaluate_contacts(pb,floorOnly,{},pb.cfg);
            bool sameFaceOk=sameFaceAgree&&!f&&!slowFloor.satisfied&&slowFloor.uniqueFaces==1;
            add("fast contact rejects two points on one target face",sameFaceOk,
                "slowFaces="+to_string(slowFloor.uniqueFaces)+", fastSatisfied="+string(f?"yes":"no")+", agree="+string(sameFaceAgree?"yes":"no"));

            ContactProofAccumulator samePoint(0.001);
            bool firstAdd=samePoint.add(11,{Vec3{1,2,3}});
            bool secondAdd=samePoint.add(12,{Vec3{1,2,3}});
            bool onePoint=!firstAdd&&!secondAdd&&samePoint.has_second&&samePoint.points.size()==1&&!samePoint.satisfied();
            SearchConfig bigEps=pb.cfg;bigEps.point_distinct_eps_mm=1000.0;
            CollisionAabbGrid cbig;cbig.build(pb,empty);
            ContactFastResult bigFr;bool bigFast=evaluate_contacts_fast(pb,corner,{},bigEps,&cbig,&bigFr);
            auto bigSlow=evaluate_contacts(pb,corner,{},bigEps);
            bool samePointGeomOk=bigSlow.uniqueFaces>=2&&bigSlow.uniquePoints==1&&!bigSlow.satisfied&&!bigFast&&!bigFr.usedFallback;
            add("fast contact rejects two target faces with only one distinct point",onePoint&&samePointGeomOk,
                "accumulatorFaces="+to_string((int)samePoint.has_second+1)+", accumulatorPoints="+to_string(samePoint.points.size())+
                ", geometryFaces="+to_string(bigSlow.uniqueFaces)+", geometryPoints="+to_string(bigSlow.uniquePoints)+", fastSatisfied="+string(bigFast?"yes":"no"));

            bool cornerFast=false;bool cornerAgree=fastEqualsReference(pb,empty,corner,pb.cfg,cornerFast);
            auto slowCorner=evaluate_contacts(pb,corner,{},pb.cfg);
            bool cornerOk=cornerAgree&&cornerFast&&slowCorner.satisfied&&slowCorner.uniqueFaces>=2&&slowCorner.uniquePoints>=2;
            add("fast contact accepts two distinct target faces and points",cornerOk,
                "slowFaces="+to_string(slowCorner.uniqueFaces)+", slowPoints="+to_string(slowCorner.uniquePoints)+", fastSatisfied="+string(cornerFast?"yes":"no"));

            Placement nearFloor{0,0,o20,0,mm2um(10),mm2um(0.04)};
            Placement outsideTol{0,0,o20,0,mm2um(10),mm2um(0.06)};
            bool nearFast=false,outsideFast=true;
            bool nearAgree=fastEqualsReference(pb,empty,nearFloor,pb.cfg,nearFast);
            bool outsideAgree=fastEqualsReference(pb,empty,outsideTol,pb.cfg,outsideFast);
            bool tolOk=nearAgree&&outsideAgree&&nearFast&&!outsideFast;
            add("fast contact preserves contact_tol boundary",tolOk,
                "z=0.04 fast="+string(nearFast?"yes":"no")+", z=0.06 fast="+string(outsideFast?"yes":"no")+
                ", agrees="+string(nearAgree&&outsideAgree?"yes":"no"));

            Placement inHole{1,0,ofill,mm2um(10),mm2um(10),0};
            bool holeFast=false;bool holeAgree=fastEqualsReference(pbh,stateWithFrame,inHole,pbh.cfg,holeFast);
            auto slowHole=evaluate_contacts(pbh,inHole,stateWithFrame.placements,pbh.cfg);
            bool holeOk=holeAgree&&holeFast&&slowHole.satisfied;
            add("fast contact preserves concave/hole geometry",holeOk,
                "slowSatisfied="+string(slowHole.satisfied?"yes":"no")+", fastSatisfied="+string(holeFast?"yes":"no")+
                ", slowFaces="+to_string(slowHole.uniqueFaces)+", agree="+string(holeAgree?"yes":"no"));
        }
        // Optional contour features: exact circle contact equations must
        // generate a real candidate without a per-edge chord search.
        {
            Json root(Json::Object{});
            root["input_version"]="feature-selftest";
            root["box"]=Json(Json::Object{{"inner_size_mm",Json::Array{100.0,100.0,40.0}},
                                           {"max_lid_mm",10.0}});
            root["search"]=Json(Json::Object{
                {"allow_layers",true},{"min_contact_faces",3},{"contact_tol_mm",0.05},
                {"min_down_face_area_mm2",0.0},{"min_support_overlap_ratio",0.1},
                {"rank_wide_side_contacts",true},{"geometric_packing",true},
                {"nominal_three_contacts",false},{"fitted_contact_bands",false},
                {"rectangular_cavity_filter",false},{"first_solution_only",true},
                {"use_contour_features",true},{"contour_anchor_min_length_mm",1.0},
                {"contour_arc_tangent_samples",4},{"contour_circle_tangent_samples",4},
                {"contour_circle_contacts",true}
            });
            Json outer(Json::Array{});
            constexpr int circle_segments=36;
            for (int i=0;i<circle_segments;++i) {
                double a=2.0*PI*static_cast<double>(i)/static_cast<double>(circle_segments);
                outer.push_back(Json::Array{10.0+10.0*cos(a),10.0+10.0*sin(a)});
            }
            Json feature(Json::Object{{"type","circle"},{"center",Json::Array{10.0,10.0}},
                {"radius_mm",10.0},{"start_angle_deg",0.0},{"end_angle_deg",360.0},
                {"sweep_deg",360.0},{"ccw",true},{"max_error_mm",0.0}});
            Json rings(Json::Array{Json::Object{{"ring","outer"},
                {"features",Json::Array{feature}}}});
            Json geometry(Json::Object{{"type","polygon_extrusion"},{"outer",outer},
                {"holes",Json::Array{}},{"height_mm",10.0},
                {"contour_features",Json(Json::Object{{"schema","seti-contour-features/v1"},
                    {"tolerance_mm",0.1},{"rings",rings}})}});
            root["parts"]=Json(Json::Array{Json::Object{{"id","disc"},{"quantity",1},
                {"phase","public_board"},{"geometry",geometry}}});
            Problem feature_problem=parse_problem_text(json_dump(root,0));
            const auto& parsed_features=
                feature_problem.parts[0].versions[0].shape.contour_features;
            bool parsed=parsed_features.present&&parsed_features.outer.size()==1&&
                parsed_features.outer[0].kind==ContourFeature::Kind::Circle&&
                fabs(parsed_features.outer[0].center.x-10.0)<1e-6&&
                fabs(parsed_features.outer[0].center.y-10.0)<1e-6&&
                fabs(parsed_features.outer[0].radius-10.0)<1e-6;
            add("contour feature parsing preserves exact circle centre/radius",
                parsed,"features="+string(parsed_features.present?"yes":"no")+
                ", outer_features="+to_string(parsed_features.outer.size()));
            // Typed contact algebra: these are the exact equation kernels used
            // by the candidate backend for line/arc/circle combinations.
            {
                auto a=ContactLocus::line({1,0},1),b=ContactLocus::line({0,1},2);
                auto points=solve_contact_loci(a,b);
                bool ok=points.size()==1&&fabs(points[0].x-1)<1e-9&&fabs(points[0].y-2)<1e-9;
                add("typed line-line contact equation",ok,"intersection="+to_string(points.size()));
            }
            {
                auto line=ContactLocus::line({1,0},0);
                auto circle=ContactLocus::circle({2,1},sqrt(5.0));
                auto points=solve_contact_loci(line,circle);
                bool ok=points.size()==2;
                if(ok){auto y0=points[0].y,y1=points[1].y;ok=fabs(points[0].x)<1e-9&&fabs(points[1].x)<1e-9&&
                    fabs(min(y0,y1))<1e-9&&fabs(max(y0,y1)-2.0)<1e-9;}
                add("typed line-circle contact equation",ok,"intersections="+to_string(points.size()));
            }
            {
                auto first=ContactLocus::circle({0,0},5),second=ContactLocus::circle({8,0},5);
                auto points=solve_contact_loci(first,second);
                bool ok=points.size()==2;
                if(ok){double y0=points[0].y,y1=points[1].y;ok=fabs(points[0].x-4)<1e-9&&
                    fabs(points[1].x-4)<1e-9&&fabs(min(y0,y1)+3)<1e-9&&fabs(max(y0,y1)-3)<1e-9;}
                add("typed circle-circle contact equation",ok,"intersections="+to_string(points.size()));
            }
            Json backend=face_tiling::candidate_backend_selftest(feature_problem);
            for(auto& item : backend.a()) results.push_back(item);
        }
    }catch(const exception&e){add("selftest harness",false,string("exception: ")+e.what());}
    return results;
}

// ---------------------------------------------------------------------------
// Output writers (JSON, human summary, lightweight OpenSCAD preview)
// ---------------------------------------------------------------------------
static string state_status_statement(const string&status,bool searchComplete,size_t nsol){
    if(nsol>0)return "Complete schemes were found by a heuristic search. They are geometrically validated candidates, not a global-optimality proof.";
    if(status=="heuristic_frontier_exhausted_incomplete_coverage")
        return "The configured beam/probe survivor frontier became empty after discarding or truncating states. Candidate coverage is incomplete; this is not a proof that no continuous 3D packing exists.";
    if(searchComplete)return "The configured finite search space/frontier was exhausted without finding a complete scheme. This is not a proof that no continuous 3D packing exists.";
    return "No complete scheme was found within this run's budget. This is not a statement that no solution exists.";
}
static string result_class_for(const string&status,bool searchComplete,size_t nsol){
    if(nsol>0)return "complete_schemes_found_heuristic";
    if(status=="heuristic_frontier_exhausted_incomplete_coverage")return "finite_frontier_exhausted_with_incomplete_coverage";
    if(searchComplete)return "finite_frontier_exhausted_no_complete_scheme";
    return "heuristic_incomplete";
}
static Json make_result_json(const Problem&pb,const SearchConfig&cfg,const Stats&stats,const SearchRunState&run,double runtime,const string&checkpointPath,const Json&resumeInfo){
    Json j(Json::Object{});
    j["schema"]="cavity-packer-result/v1";
    j["candidate_policy_version"]=CANDIDATE_POLICY_VERSION;
    j["input_version"]=pb.input_version;
    j["input_path"]=pb.source_path;
    if(pb.raw_input.has("source"))j["source"]=pb.raw_input.at("source");
    j["ignored_types"]=Json(Json::Array{});
    for(auto&id:pb.ignored_type_ids)j["ignored_types"].push_back(id);
    if(pb.raw_input.has("inventory_coverage"))j["inventory_coverage"]=pb.raw_input.at("inventory_coverage");
    if(pb.raw_input.has("inventory_summary"))j["inventory_summary"]=pb.raw_input.at("inventory_summary");
    j["result_class"]=result_class_for(run.status,run.search_complete,run.solutions.size());
    j["search_status"]=run.status;
    j["search_complete_for_this_frontier"]=run.search_complete;
    j["frontier_exhausted_for_configured_beam"]=run.frontier_exhausted;
    j["coverage_incomplete"]=run.coverage_incomplete;
    j["disclaimer"]=state_status_statement(run.status,run.search_complete,run.solutions.size());
    j["box"]=Json(Json::Object{});
    j["box"]["inner_size_mm"]=Json(Json::Array{pb.boxL,pb.boxW,pb.boxH});
    j["box"]["top_allowance_mm"]=pb.max_lid_mm;
    j["box"]["absolute_top_z_mm"]=pb.zmax;
    j["box"]["lid_height_definition"]="max(top Z over all placed parts) - box inner height; negative is allowed";
    j["contact_rule"]="Each newly added part must have at least two distinguishable contact points on at least two distinct target boundary faces (box floor/walls or already placed parts). Same target face twice fails; the part's own face is not counted as a second target face. No virtual top face and no gravity.";
    j["candidate_generation"]="Primary candidates are exact wall/face/edge alignments and finite 1 mm (configurable) samples for remaining free directions with a hard candidate cap. No whole-box 1 mm 3D voxel sweep.";
    j["curve_geometry"]=curve_geometry_stats(pb);
    j["down_face_area_policy"]="A logical face is emitted as a down orientation only when its real area is strictly >100 mm^2. Polygon hole area is subtracted. A version with no qualifying supported face gets zero orientations and an explicit limitation record.";
    j["search_config"]=config_to_json(cfg);
    j["statistics"]=stats_to_json(stats);
    double unique=stats.uniqueStates.load(),dup=stats.duplicateHits.load();
    j["statistics"]["threads_used"]=cfg.threads;
    j["statistics"]["runtime_sec"]=runtime;
    j["statistics"]["duplicate_rate"]=(unique+dup>0?dup/(unique+dup):0.0);
    j["statistics"]["effective_unique_states_per_sec"]=(runtime>1e-9?unique/runtime:0.0);
    j["statistics"]["peak_frontier"]=(int64_t)max(stats.peakFrontier.load(),run.frontier.size());
    j["statistics"]["peak_memory_mb"]=stats.peakMemoryBytes.load()/(1024.0*1024.0);
    j["limitations"]=Json(Json::Array{});
    for(auto&s:pb.limitations){j["limitations"].push_back(s);}
    j["limitations"].push_back("The search uses one heuristic type-selection order per state (fewest probe candidates, then larger volume). It does not exhaust all type-order permutations; this is a documented heuristic limit.");
    j["limitations"].push_back("Authoritative geometry is a line/circular-arc profile. The outer/holes point ring is a derived, error-bounded acceleration cache and is not used as the final collision/support representation. General triangular meshes and polygonal side-face-down orientations are not implemented.");
    j["limitations"].push_back("A timeout, candidate truncation, beam truncation, memory stop or empty finite frontier is not proof of infeasibility.");
    j["limitations"].push_back("memory_budget_mb is an estimated state/key memory budget, not a strict process RSS cap; candidates and checkpoint serialization can temporarily exceed it, and memory stops are checkpointed at the next safe layer boundary.");
    j["geometry_versions"]=Json(Json::Array{});
    j["unplaceable_versions"]=Json(Json::Array{});
    j["required_types_without_placeable_version"]=Json(Json::Array{});
    for(size_t ti=0;ti<pb.parts.size();++ti){
        size_t placeableVersions=0;
        for(size_t vi=0;vi<pb.parts[ti].versions.size();++vi){
            const auto&v=pb.parts[ti].versions[vi];Json gv(Json::Object{});
            bool placeable=v.capacity_valid&&!v.orientations.empty();
            if(placeable)++placeableVersions;
            gv["type_id"]=pb.parts[ti].id;gv["version_id"]=v.shape.version_id;gv["phase_index"]=pb.parts[ti].phase;
            gv["geometry_kind"]=(v.shape.kind==ShapeDef::Kind::Box?"box":"polygon_extrusion");
            gv["orientation_count"]=(int64_t)v.orientations.size();
            gv["capacity_valid"]=v.capacity_valid;if(!v.capacity_valid)gv["capacity_reason"]=v.capacity_reason;
            gv["placeable"]=placeable;
            if(v.shape.kind==ShapeDef::Kind::Box)gv["outer_size_mm"]=Json(Json::Array{v.shape.base_box_size.x,v.shape.base_box_size.y,v.shape.base_box_size.z});
            j["geometry_versions"].push_back(gv);
            if(!placeable){
                Json uv(Json::Object{});uv["type_id"]=pb.parts[ti].id;uv["version_id"]=v.shape.version_id;
                string why;
                if(!v.capacity_valid)why=("capacity: "+v.capacity_reason);
                if(v.orientations.empty())why+=(why.empty()?"":"; ")+string("no supported logical down face with area strictly >100 mm^2");
                uv["reason"]=why;j["unplaceable_versions"].push_back(uv);
            }
        }
        if(placeableVersions==0)j["required_types_without_placeable_version"].push_back(pb.parts[ti].id);
    }
    j["adjustable_box_candidates"]=Json(Json::Array{});
    for(size_t ti=0;ti<pb.parts.size();++ti){
        if(!pb.parts[ti].adjustable.present)continue;
        const auto&A=pb.parts[ti].adjustable;
        for(size_t vi=0;vi<pb.parts[ti].versions.size();++vi){
            const auto&v=pb.parts[ti].versions[vi];Json ac(Json::Object{});
            ac["type_id"]=pb.parts[ti].id;ac["version_id"]=v.shape.version_id;ac["capacity_valid"]=v.capacity_valid;ac["capacity_reason"]=v.capacity_reason;
            if(v.shape.kind==ShapeDef::Kind::Box){
                Vec3 o=v.shape.base_box_size;double ix=0,iy=0,iz=0,cap=0;effective_version_inner_capacity(pb.parts[ti],v,ix,iy,iz,cap);
                ac["outer_size_mm"]=Json(Json::Array{o.x,o.y,o.z});ac["inner_size_mm"]=Json(Json::Array{ix,iy,iz});
                ac["inner_capacity_ml"]=cap;ac["required_volume_ml"]=A.required_volume_ml;
                ac["minimum_inner_mm"]=Json(Json::Array{A.min_inner.x,A.min_inner.y,A.min_inner.z});
                ac["wall_mm"]=A.wall_mm;ac["bottom_mm"]=A.bottom_mm;ac["lid_mm"]=A.lid_mm;
                ac["capacity_is_declared"]=v.declared_capacity_ml>=0;ac["inner_size_is_declared"]=v.has_declared_inner;
                if(!v.capacity_source.empty())ac["capacity_source"]=v.capacity_source;
            }
            Json obs(Json::Array{});
            for(size_t si=0;si<run.solutions.size();++si)for(auto&pl:run.solutions[si].witness)if(pl.type==(int)ti&&pl.version==(int)vi){Json o;o["source"]="solution";o["solution_id"]=(int64_t)(si+1);o["position_mm"]=Json(Json::Array{um2mm(pl.x_um),um2mm(pl.y_um),um2mm(pl.z_um)});obs.push_back(o);}
            for(size_t li=0;li<run.local_states.size();++li)for(auto&pl:run.local_states[li].witness)if(pl.type==(int)ti&&pl.version==(int)vi){Json o;o["source"]="local_state";o["local_state_id"]=(int64_t)(li+1);o["position_mm"]=Json(Json::Array{um2mm(pl.x_um),um2mm(pl.y_um),um2mm(pl.z_um)});obs.push_back(o);}
            ac["observed_cavity_positions"]=obs;ac["note"]="Only size versions passing the declared inner-capacity/min-inner checks enter the search. Positions are actual placements, not arbitrary cavity guesses.";
            j["adjustable_box_candidates"].push_back(ac);
        }
    }
    j["search_diagnostics"]=Json(Json::Object{});
    {
        Json d(Json::Object{});
        size_t totalPhysical=0;for(auto&p:pb.parts)totalPhysical+=(size_t)p.quantity;
        d["total_inventory_classes"]=(int64_t)pb.parts.size();
        d["total_physical_parts_required"]=(int64_t)totalPhysical;
        d["ignored_types"]=Json(Json::Array{});for(auto&id:pb.ignored_type_ids)d["ignored_types"].push_back(id);
        d["depth_definition"]="placed physical parts; identical quantity is counted as separate physical pieces even though represented by one interchangeable type";
        size_t maxDepth=stats.maxPlacedCount.load();
        for(auto&s:run.frontier)maxDepth=max(maxDepth,s.placements.size());
        for(auto&s:run.open_parents)maxDepth=max(maxDepth,s.placements.size());
        for(auto&s:run.open_children)maxDepth=max(maxDepth,s.placements.size());
        for(auto&s:run.local_states)maxDepth=max(maxDepth,s.placements.size());
        for(auto&s:run.solutions)maxDepth=max(maxDepth,s.witness.size());
        d["max_placed_count"]= (int64_t)maxDepth;
        d["max_placed_fraction"]= totalPhysical? (double)maxDepth/(double)totalPhysical : 0.0;
        auto mapJson=[&](const auto&m){Json o(Json::Object{});for(auto&[k,v]:m)o[to_string(k)]=(int64_t)v;return o;};
        map<int,size_t> tries,accepts,trunc,probeTrunc,expByType;map<size_t,size_t> expDepth,expPhase;
        {
            lock_guard<mutex> lk(stats.detailMutex);
            tries=stats.attemptsByType;accepts=stats.acceptedByType;trunc=stats.truncationsByType;
            probeTrunc=stats.probeTruncationsByType;expByType=stats.expandedByType;
            expDepth=stats.expandedByDepth;expPhase=stats.expandedByPhase;
        }
        auto byType=[&](const map<int,size_t>&m){Json o(Json::Object{});for(auto&[idx,v]:m)if(idx>=0&&idx<(int)pb.parts.size())o[pb.parts[(size_t)idx].id]=(int64_t)v;return o;};
        d["expanded_states_by_depth"]=mapJson(expDepth);
        d["expanded_states_by_phase"]=mapJson(expPhase);
        d["expanded_states_by_type"]=byType(expByType);
        d["candidate_attempts_by_type"]=byType(tries);
        d["candidate_accepts_by_type"]=byType(accepts);
        d["candidate_truncations_by_type"]=byType(trunc);
        d["probe_truncations_by_type"]=byType(probeTrunc);
        map<string,size_t> oa,oacc,otr,obu,oena;
        map<string,size_t> xa,xg,xt;
        vector<DeadEndRecord> des;size_t zea,zsa,zeg,zsg;
        {lock_guard<mutex> lk(stats.detailMutex);oa=stats.orientationAttempts;oacc=stats.orientationAccepted;otr=stats.orientationTruncations;
         obu=stats.orientationBudgetUncovered;oena=stats.orientationExhaustedNoAccept;
         xa=stats.xySourceAttempts;xg=stats.xySourceGenerated;xt=stats.xySourceTruncated;des=stats.deadEnds;}
        zea=stats.zExactAttempts.load();zsa=stats.zSampleAttempts.load();zeg=stats.zExactGenerated.load();zsg=stats.zSampleGenerated.load();
        auto orientJson=[&](const map<string,size_t>&m){Json o(Json::Object{});for(auto&[k,v]:m){auto p=k.find('|');string label=k;if(p!=string::npos){int ti=stoi(k.substr(0,p));if(ti>=0&&ti<(int)pb.parts.size())label=pb.parts[(size_t)ti].id+k.substr(p);}o[label]=(int64_t)v;}return o;};
        auto stringMapJson=[&](const map<string,size_t>&m){Json o(Json::Object{});for(auto&[k,v]:m)o[k]=(int64_t)v;return o;};
        d["candidate_attempts_by_version_orientation"]=orientJson(oa);
        d["candidate_accepts_by_version_orientation"]=orientJson(oacc);
        d["candidate_truncations_by_version_orientation"]=orientJson(otr);
        d["orientation_budget_uncovered"]=orientJson(obu);
        d["orientation_exhausted_no_accept"]=orientJson(oena);
        d["xy_source_attempts"]=stringMapJson(xa);
        d["xy_source_generated"]=stringMapJson(xg);
        d["xy_source_truncated"]=stringMapJson(xt);
        d["z_exact_attempts"]=(int64_t)zea;d["z_sample_attempts"]=(int64_t)zsa;
        d["z_exact_generated"]=(int64_t)zeg;d["z_sample_generated"]=(int64_t)zsg;
        Json desj(Json::Array{});for(auto&r:des)desj.push_back(dead_end_to_json(r));d["dead_end_failures"]=desj;
        d["continuation_attempts_for_expansion"]=(int64_t)stats.continuationAttempts.load();
        d["continuation_accepted_for_expansion"]=(int64_t)stats.continuationAccepted.load();
        d["type_branches_selected"]=(int64_t)stats.typeBranchesSelected.load();
        d["multi_type_branch_config"]=cfg.multi_type_branch;
        d["max_type_branches_config"]=(int64_t)cfg.max_type_branches;
        d["probe_generation_calls"]=(int64_t)stats.probeGenerationCalls.load();
        d["full_generation_calls"]=(int64_t)stats.fullGenerationCalls.load();
        d["probe_calls_per_shortlist_call"]=(stats.probeShortlistCalls.load()? (double)stats.probeGenerationCalls.load()/(double)stats.probeShortlistCalls.load():0.0);
        d["selected_probe_attempt_reuse_ratio"]=(stats.probeAttempts.load()? (double)stats.reusedProbeAttempts.load()/(double)stats.probeAttempts.load():0.0);
        d["probe_shortlist_calls"]=(int64_t)stats.probeShortlistCalls.load();
        d["probe_types_skipped_by_shortlist"]=(int64_t)stats.probeTypesSkippedByShortlist.load();
        d["probe_types_static_unfit"]=(int64_t)stats.probeTypesStaticUnfit.load();
        d["reused_probe_attempts_for_expansion"]=(int64_t)stats.reusedProbeAttempts.load();
        d["reused_probe_candidates_for_expansion"]=(int64_t)stats.reusedProbeCandidates.load();
        map<int,size_t> fDepth,fPhase;
        auto addFrontier=[&](const vector<State>&v){for(auto&s:v){++fDepth[s.placements.size()];++fPhase[(size_t)s.phase];}};
        if(run.open_active){addFrontier(run.open_parents);addFrontier(run.open_children);}else addFrontier(run.frontier);
        d["final_frontier_size"]=(int64_t)(run.open_active?run.open_parents.size()+run.open_children.size():run.frontier.size());
        d["final_pending_parents"]=(int64_t)run.open_parents.size();
        d["final_open_children"]=(int64_t)run.open_children.size();
        d["open_layer_active"]=run.open_active;
        d["frontier_exhausted_for_configured_beam"]=run.frontier_exhausted;
        d["coverage_incomplete"]=run.coverage_incomplete;
        d["coverage_incomplete_failures"]=(int64_t)stats.coverageIncompleteFailures.load();
        d["retry_rounds"]=(int64_t)run.retry_rounds;
        d["final_frontier_by_depth"]=mapJson(fDepth);
        d["final_frontier_by_phase"]=mapJson(fPhase);
        d["layer_progress"]=j["statistics"]["layer_stats"];
        d["wall_runtime_sec"]=runtime;
        d["time_breakdown_sec"]=j["statistics"]["time_breakdown_sec"];
        d["note"]="Depth is the number of placed physical parts. Candidate truncation counts generation calls whose accepted-candidate cap or internal alignment/sample cap was hit; it is a heuristic discard signal, not a proof of infeasibility. Time breakdown values are aggregate worker work time summed across threads, not wall-clock time.";
        j["search_diagnostics"]=d;
    }
    j["resume_info"]=resumeInfo;
    j["solutions"]=Json(Json::Array{});
    int idx=1;for(auto&s:run.solutions)j["solutions"].push_back(solution_to_json(pb,s,idx++));
    j["local_states"]=Json(Json::Array{});
    for(auto&s:run.local_states){Json ls=state_to_json(pb,s,true);ls["normalized_key"]=base64_encode(s.key);j["local_states"].push_back(ls);}
    j["checkpoint_path"]=checkpointPath;
    return j;
}
static void write_scad_outputs(const Problem&pb,const SearchRunState&run,const string&dir){
    fs::create_directories(dir);
    ostringstream lib;
    lib << "// Auto-generated cavity-packer geometry library. One module per part version.\n";
    lib << "// This file contains only shared public geometry; placements live in preview.scad.\n$fn=48;\n\n";
    for(size_t ti=0;ti<pb.parts.size();++ti){
        for(size_t vi=0;vi<pb.parts[ti].versions.size();++vi){
            const auto&v=pb.parts[ti].versions[vi]; const auto&sh=v.shape;
            lib<<"module geo_t"<<ti<<"_v"<<vi<<"(){\n";
            if(sh.kind==ShapeDef::Kind::Box){
                lib<<"  cube(["<<fmt_num(sh.base_box_size.x)<<","<<fmt_num(sh.base_box_size.y)<<","<<fmt_num(sh.base_box_size.z)<<"], center=false);\n";
            }else{
                vector<Vec2> pts=sh.base_poly.outer; vector<vector<int>> paths; vector<int> outer;for(size_t i=0;i<pts.size();++i)outer.push_back((int)i);paths.push_back(outer);
                for(auto&h:sh.base_poly.holes){vector<int> path;for(auto&q:h){path.push_back((int)pts.size());pts.push_back(q);}paths.push_back(path);}
                lib<<"  linear_extrude(height="<<fmt_num(sh.height)<<", convexity=10) polygon(points=[";
                for(size_t i=0;i<pts.size();++i){if(i)lib<<",";lib<<"["<<fmt_num(pts[i].x)<<","<<fmt_num(pts[i].y)<<"]";}
                lib<<"], paths=[";
                for(size_t pi=0;pi<paths.size();++pi){if(pi)lib<<",";lib<<"[";for(size_t k=0;k<paths[pi].size();++k){if(k)lib<<",";lib<<paths[pi][k];}lib<<"]";}
                lib<<"]);\n";
            }
            lib<<"}\n\n";
        }
    }
    write_text_atomic((fs::path(dir)/"cavity-geometries.scad").string(),lib.str());
    ostringstream o;
    o << "// Lightweight OpenSCAD preview. No union/difference operation is applied to the whole packing.\n";
    o << "// Geometry is included once from cavity-geometries.scad; placements only reference modules.\n";
    o << "include <cavity-geometries.scad>\n\n";
    auto emit=[&](const vector<Placement>&placements,const string&name,int colorIndex){
        o<<"module "<<name<<"(){\n";
        for(size_t i=0;i<placements.size();++i){const auto&p=placements[i];const auto&oriented=oriented_of(pb,p);auto m=oriented.transform;
            m[3]+=um2mm(p.x_um);m[7]+=um2mm(p.y_um);m[11]+=um2mm(p.z_um);
            o<<"  color(["<<(0.25+0.13*(colorIndex%6))<<","<<(0.45+0.11*(i%4))<<","<<(0.7-0.09*(i%5))<<",0.82]) multmatrix([";
            for(int r=0;r<4;++r){if(r)o<<",";o<<"[";for(int c=0;c<4;++c){if(c)o<<",";o<<fmt_num(m[r*4+c]);}o<<"]";}
            o<<"]) geo_t"<<p.type<<"_v"<<p.version<<"();\n";
        }
        o<<"}\n\n";
    };
    for(size_t i=0;i<run.solutions.size();++i)emit(run.solutions[i].witness,"solution_"+to_string(i+1)+"_preview",(int)i);
    for(size_t i=0;i<run.local_states.size();++i)emit(run.local_states[i].witness,"local_state_"+to_string(i+1)+"_preview",(int)(i+3));
    if(!run.solutions.empty()){
        o<<"SHOW_SOLUTION = 1; // change to another 1-based solution id, or set to 0 to hide\n";
        o<<"if (SHOW_SOLUTION > 0) {\n";
        for(size_t i=0;i<run.solutions.size();++i)o<<"  if (SHOW_SOLUTION == "<<(i+1)<<") solution_"<<(i+1)<<"_preview();\n";
        o<<"}\n";
    }else if(!run.local_states.empty()){
        o<<"SHOW_LOCAL_STATE = 1;\nif (SHOW_LOCAL_STATE > 0) local_state_1_preview();\n";
    }else{o<<"// No complete or local state available to preview.\n";}
    write_text_atomic((fs::path(dir)/"preview.scad").string(),o.str());
}
static void write_human_summary(const Problem&pb,const SearchConfig&cfg,const Stats&stats,const SearchRunState&run,double runtime,const string&dir,const string&checkpointPath,const Json&resumeInfo){
    ostringstream o;
    o << "cavity-packer run summary\n";
    o << "========================\n";
    o << "input: " << pb.source_path << "\n";
    if(!pb.ignored_type_ids.empty()){o << "ignored types (diagnostic):";for(auto&id:pb.ignored_type_ids)o<<" "<<id;o<<"\n";}
    o << "box inner: " << fmt_num(pb.boxL) << " x " << fmt_num(pb.boxW) << " x " << fmt_num(pb.boxH) << " mm\n";
    o << "hard lid allowance: " << fmt_num(pb.max_lid_mm) << " mm; absolute top: " << fmt_num(pb.zmax) << " mm\n";
    o << "status: " << run.status << "\n";
    o << "result class: " << result_class_for(run.status,run.search_complete,run.solutions.size()) << "\n";
    o << "complete schemes found: " << run.solutions.size() << "\n";
    o << "frontier exhausted under configured beam/probe policy: " << (run.frontier_exhausted?"yes":"no") << "\n";
    o << "global candidate coverage complete: " << (run.search_complete?"yes":"no") << "\n";
    if(run.frontier_exhausted&&run.coverage_incomplete)o << "coverage-incomplete failures saved: " << stats.coverageIncompleteFailures.load() << "\n";
    o << "runtime: " << fixed << setprecision(3) << runtime << " s\n";
    o << "threads: " << cfg.threads << "\n";
    o << "nodes expanded: " << stats.nodesExpanded.load() << "\n";
    o << "unique states: " << stats.uniqueStates.load() << "\n";
    o << "duplicate hits: " << stats.duplicateHits.load() << "\n";
    o << "candidate attempts (expansion): " << stats.candidateAttempts.load() << ", accepted: " << stats.candidatesAccepted.load() << "\n";
    o << "probe attempts: " << stats.probeAttempts.load() << ", total attempts including probe: " << (stats.candidateAttempts.load()+stats.probeAttempts.load()) << "\n";
    o << "probe generation calls: " << stats.probeGenerationCalls.load() << ", full generation calls: " << stats.fullGenerationCalls.load() << "\n";
    o << "probe shortlist calls: " << stats.probeShortlistCalls.load() << ", skipped by shortlist: " << stats.probeTypesSkippedByShortlist.load() << ", static-unfit type checks: " << stats.probeTypesStaticUnfit.load() << "\n";
    o << "reused selected probe attempts for expansion: " << stats.reusedProbeAttempts.load() << ", reused candidates: " << stats.reusedProbeCandidates.load() << "\n";
    o << "rejections: collision=" << stats.collisionRejects.load() << ", contact=" << stats.contactRejects.load() << ", bounds=" << stats.boundsRejects.load() << ", height=" << stats.heightRejects.load() << "\n";
    o << "candidate truncations: " << stats.candidateTruncations.load() << "\n";
    o << "beam-discarded states: " << stats.beamDiscards.load() << "\n";
    o << "peak frontier: " << stats.peakFrontier.load() << "\n";
    o << "peak estimated memory: " << fixed << setprecision(2) << stats.peakMemoryBytes.load()/(1024.0*1024.0) << " MiB\n";
    o << "checkpoint: " << checkpointPath << "\n";
    o << "\n" << state_status_statement(run.status,run.search_complete,run.solutions.size()) << "\n\n";
    if(!run.solutions.empty()){
        o << "Validated complete schemes:\n";
        for(size_t i=0;i<run.solutions.size();++i){auto&s=run.solutions[i];o<<"  #"<<(i+1)<<": total height="<<fixed<<setprecision(3)<<s.total_height<<" mm, lid height="<<s.lid_height<<" mm, validation=passed\n";}
        o << "\n";
    }
    o << "Explicit limitations:\n";
    for(auto&s:pb.limitations)o<<"  - "<<s<<"\n";
    o<<"  - Heuristic type order, beam width, candidate cap, and time limit mean this is not a global optimality or infeasibility proof.\n";
    o<<"  - General triangular meshes and polygonal side-face-down orientations are rejected/not generated rather than silently boxed.\n";
    o << "\nResume info: " << json_dump(resumeInfo,0) << "\n";
    write_text_atomic((fs::path(dir)/"summary.txt").string(),o.str());
}

// ---------------------------------------------------------------------------
// CLI
// ---------------------------------------------------------------------------
struct CliOptions {
    string input,output,resume,checkpoint;
    string layout_seed;
    string verify_layout;
    string probe_seed,probe_type;
    optional<double> probe_seconds;
    optional<size_t> probe_release;
    string backtrack_seed;
    vector<string> backtrack_targets,backtrack_release;
    optional<double> backtrack_seconds;
    optional<size_t> backtrack_max_candidates;
    // Empty-box dynamic hardest-first DFS prototype.  Unlike --backtrack-seed
    // this mode never needs a hand-authored starting layout.
    bool hardest_first=false;
    bool hardest_first_mrv=false;
    bool hardest_first_context_switch=false;
    string hardest_first_seed;
    optional<double> hardest_first_seconds;
    optional<size_t> hardest_first_top_k;
    optional<size_t> hardest_first_probe_candidates;
    optional<size_t> hardest_first_batch;
    optional<double> hardest_first_progress_every_sec;
    optional<size_t> hardest_first_max_trials_per_frame;
    bool hardest_first_honor_phases=false;
    bool hardest_first_dynamic_branch_order=false;
    vector<string> ignore_types;
    vector<string> defer_types;
    optional<int> threads;
    optional<double> time_sec, checkpoint_every_sec;
    optional<size_t> beam_width,max_candidates,probe_candidates,probe_shortlist,max_expansions,max_solutions,max_local_states,memory_mb,checkpoint_every;
    optional<size_t> max_type_branches,probe_attempt_budget,expansion_attempt_budget;
    optional<size_t> retry_limit;
    optional<double> sample_step,contact_tol,collision_eps,point_distinct_eps,retry_scale;
    optional<double> contour_anchor_min_length;
    optional<double> contour_arc_candidate_min_length;
    optional<double> contour_arc_candidate_min_radius;
    bool use_contour_features=false;
    bool contact_events=false;
    bool contact_groups=false;
    bool improve_after_solution=false;
    bool internal_lns=false;
    bool no_contour_circle_contacts=false;
    bool retry_on_exhaustion=false;
    bool retry_restart_from_root=false;
    optional<unsigned> seed;
    bool reuse_adjusted_checkpoint=false;
    bool no_checkpoint=false;
    bool debug_profile=false;
    bool local_rect_cover=false;
    bool cavity_constraints=false;
    bool largest_remaining_cavity_prune=false;
    bool largest_remaining_cavity_shape_prune=false;
    bool largest_remaining_cavity_exact_prune=false;
    bool box_aabb_lookahead_prune=false;
    bool candidate_reuse_probe=false;
    bool cavity_metrics=false;
    bool cavity_line_localization=false;
    bool cavity_source_prescreen=false;
    bool convert_checkpoint=false;
    bool no_scad=false;
    bool preprocess=false;
    string preprocess_reference;
    optional<double> preprocess_tolerance;
    optional<double> preprocess_box_fill_ratio;
    bool multi_type_branch=false;
    bool selftest=false;
    bool three_face=false;
    bool face_tiling=false;
    bool gpu_validation=false;
    bool gpu_golden_test=false;
    bool help=false;
};
static long long parse_ll_arg(const string&s,const string&flag){try{size_t p=0;long long v=stoll(s,&p);if(p!=s.size())throw;return v;}catch(...){throw runtime_error("INVALID: bad numeric value for "+flag+": "+s);}}
static double parse_double_arg(const string&s,const string&flag){try{size_t p=0;double v=stod(s,&p);if(p!=s.size()||!std::isfinite(v))throw;return v;}catch(...){throw runtime_error("INVALID: bad numeric value for "+flag+": "+s);}}
static CliOptions parse_cli(int argc,char**argv){
    CliOptions o;
    auto need=[&](int&i,const string&flag)->string{if(i+1>=argc)throw runtime_error("INVALID: missing value after "+flag);return argv[++i];};
    for(int i=1;i<argc;++i){
        string a=argv[i];
        if(a=="--input")o.input=need(i,a);
        else if(a=="--output")o.output=need(i,a);
        else if(a=="--resume")o.resume=need(i,a);
        else if(a=="--verify-layout")o.verify_layout=need(i,a);
        else if(a=="--layout-seed"||a=="--seed-layout"||a=="--initial-layout"||a=="--start-layout")o.layout_seed=need(i,a);
        else if(a=="--probe-seed")o.probe_seed=need(i,a);
        else if(a=="--probe-type")o.probe_type=need(i,a);
        else if(a=="--probe-seconds")o.probe_seconds=parse_double_arg(need(i,a),a);
        else if(a=="--probe-release")o.probe_release=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--backtrack-seed")o.backtrack_seed=need(i,a);
        else if(a=="--backtrack-target")o.backtrack_targets.push_back(need(i,a));
        else if(a=="--backtrack-release")o.backtrack_release.push_back(need(i,a));
        else if(a=="--backtrack-seconds")o.backtrack_seconds=parse_double_arg(need(i,a),a);
        else if(a=="--backtrack-max-candidates")o.backtrack_max_candidates=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--hardest-first")o.hardest_first=true;
        else if(a=="--hardest-first-mrv")o.hardest_first_mrv=true;
        else if(a=="--hardest-first-context-switch")o.hardest_first_context_switch=true;
        else if(a=="--hardest-first-seed")o.hardest_first_seed=need(i,a);
        else if(a=="--hardest-first-seconds")o.hardest_first_seconds=parse_double_arg(need(i,a),a);
        else if(a=="--hardest-first-top-k")o.hardest_first_top_k=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--hardest-first-probe-candidates")o.hardest_first_probe_candidates=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--hardest-first-batch")o.hardest_first_batch=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--hardest-first-progress-every-sec")o.hardest_first_progress_every_sec=parse_double_arg(need(i,a),a);
        else if(a=="--hardest-first-max-trials-per-frame")o.hardest_first_max_trials_per_frame=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--hardest-first-honor-phases")o.hardest_first_honor_phases=true;
        else if(a=="--hardest-first-dynamic-branch-order")o.hardest_first_dynamic_branch_order=true;
        else if(a=="--checkpoint")o.checkpoint=need(i,a);
        else if(a=="--ignore-type")o.ignore_types.push_back(need(i,a));
        else if(a=="--defer-type")o.defer_types.push_back(need(i,a));
        else if(a=="--threads")o.threads=(int)parse_ll_arg(need(i,a),a);
        else if(a=="--time")o.time_sec=parse_double_arg(need(i,a),a);
        else if(a=="--checkpoint-every-sec"){
            o.checkpoint_every_sec=parse_double_arg(need(i,a),a);
            if(*o.checkpoint_every_sec<0 || *o.checkpoint_every_sec>1e9)
                throw runtime_error("INVALID: --checkpoint-every-sec must be between 0 and 1e9");
        }
        else if(a=="--beam-width")o.beam_width=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--max-candidates")o.max_candidates=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--probe-candidates")o.probe_candidates=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--probe-shortlist")o.probe_shortlist=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--max-type-branches")o.max_type_branches=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--probe-attempt-budget")o.probe_attempt_budget=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--expansion-attempt-budget")o.expansion_attempt_budget=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--multi-type-branch")o.multi_type_branch=true;
        else if(a=="--retry-on-exhaustion")o.retry_on_exhaustion=true;
        else if(a=="--retry-restart-from-root")o.retry_restart_from_root=true;
        else if(a=="--retry-limit")o.retry_limit=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--retry-scale")o.retry_scale=parse_double_arg(need(i,a),a);
        else if(a=="--max-expansions")o.max_expansions=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--max-solutions")o.max_solutions=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--max-local-states")o.max_local_states=(size_t)max(0LL,parse_ll_arg(need(i,a),a));
        else if(a=="--memory-mb")o.memory_mb=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--checkpoint-every")o.checkpoint_every=(size_t)max(1LL,parse_ll_arg(need(i,a),a));
        else if(a=="--sample-step")o.sample_step=parse_double_arg(need(i,a),a);
        else if(a=="--contact-tol")o.contact_tol=parse_double_arg(need(i,a),a);
        else if(a=="--collision-eps")o.collision_eps=parse_double_arg(need(i,a),a);
        else if(a=="--point-distinct-eps")o.point_distinct_eps=parse_double_arg(need(i,a),a);
        else if(a=="--use-contour-features")o.use_contour_features=true;
        else if(a=="--contact-events")o.contact_events=true;
        else if(a=="--contact-groups")o.contact_events=o.contact_groups=true;
        else if(a=="--improve-after-solution")o.improve_after_solution=true;
        else if(a=="--internal-lns")o.internal_lns=true;
        else if(a=="--contour-anchor-min-length")o.contour_anchor_min_length=parse_double_arg(need(i,a),a);
        else if(a=="--contour-arc-min-length")o.contour_arc_candidate_min_length=parse_double_arg(need(i,a),a);
        else if(a=="--contour-arc-min-radius")o.contour_arc_candidate_min_radius=parse_double_arg(need(i,a),a);
        else if(a=="--no-contour-circle-contacts")o.no_contour_circle_contacts=true;
        else if(a=="--seed") {
            // Backward compatibility: --seed remains the deterministic random
            // seed when numeric.  A nonnumeric value is interpreted as the
            // unified layout seed path so older experiment launchers can pass
            // a layout file without a second flag.
            const string value=need(i,a);
            size_t parsed=0;
            try {
                const long long number=stoll(value,&parsed);
                if (parsed!=value.size()) throw runtime_error("not numeric");
                o.seed=static_cast<unsigned>(number);
            } catch (...) {
                o.layout_seed=value;
            }
        }
        else if(a=="--reuse-adjusted-checkpoint")o.reuse_adjusted_checkpoint=true;
        else if(a=="--no-checkpoint")o.no_checkpoint=true;
        else if(a=="--debug-profile")o.debug_profile=true;
        else if(a=="--local-rect-cover")o.local_rect_cover=true;
        else if(a=="--cavity-constraints")o.cavity_constraints=true;
        else if(a=="--largest-remaining-cavity-prune")o.largest_remaining_cavity_prune=true;
        else if(a=="--largest-remaining-cavity-shape-prune")o.largest_remaining_cavity_shape_prune=true;
        else if(a=="--largest-remaining-cavity-exact-prune")o.largest_remaining_cavity_exact_prune=true;
        else if(a=="--box-aabb-lookahead-prune")o.box_aabb_lookahead_prune=true;
        else if(a=="--candidate-reuse-probe")o.candidate_reuse_probe=true;
        else if(a=="--cavity-metrics")o.cavity_metrics=true;
        else if(a=="--cavity-line-localization")o.cavity_line_localization=true;
        else if(a=="--cavity-source-prescreen")o.cavity_source_prescreen=true;
        else if(a=="--convert-checkpoint")o.convert_checkpoint=true;
        else if(a=="--no-scad")o.no_scad=true;
        else if(a=="--preprocess")o.preprocess=true;
        else if(a=="--preprocess-reference")o.preprocess_reference=need(i,a);
        else if(a=="--preprocess-tolerance")o.preprocess_tolerance=parse_double_arg(need(i,a),a);
        else if(a=="--preprocess-box-fill-ratio")o.preprocess_box_fill_ratio=parse_double_arg(need(i,a),a);
        else if(a=="--selftest")o.selftest=true;
        else if(a=="--three-face")o.three_face=true;
        else if(a=="--face-tiling")o.face_tiling=true;
        else if(a=="--gpu-validation")o.gpu_validation=true;
        else if(a=="--gpu-golden-test")o.gpu_golden_test=true;
        else if(a=="--help"||a=="-h")o.help=true;
        else throw runtime_error("INVALID: unknown argument '"+a+"'");
    }
    return o;
}
static void apply_runtime_overrides(SearchConfig&cfg,const CliOptions&o){
    if(o.threads)cfg.threads=max(1,*o.threads);
    if(o.time_sec)cfg.time_budget_sec=*o.time_sec;
    if(o.beam_width)cfg.beam_width=*o.beam_width;
    if(o.max_candidates)cfg.max_candidates_per_state=*o.max_candidates;
    if(o.probe_candidates)cfg.probe_candidates=*o.probe_candidates;
    if(o.probe_shortlist)cfg.probe_shortlist=*o.probe_shortlist;
    if(o.max_type_branches)cfg.max_type_branches=*o.max_type_branches;
    if(o.retry_on_exhaustion)cfg.retry_on_exhaustion=true;
    if(o.retry_restart_from_root)cfg.retry_restart_from_root=true;
    if(o.retry_limit)cfg.retry_limit=*o.retry_limit;
    if(o.retry_scale)cfg.retry_scale=*o.retry_scale;
    if(o.probe_attempt_budget)cfg.probe_attempt_budget=*o.probe_attempt_budget;
    if(o.expansion_attempt_budget)cfg.expansion_attempt_budget=*o.expansion_attempt_budget;
    if(o.multi_type_branch){cfg.multi_type_branch=true;if(cfg.max_type_branches<2)cfg.max_type_branches=2;}
    if(o.max_expansions)cfg.max_expansions=*o.max_expansions;
    if(o.max_solutions)cfg.max_solutions=*o.max_solutions;
    if(o.max_local_states)cfg.max_local_states=*o.max_local_states;
    if(o.memory_mb)cfg.memory_budget_mb=*o.memory_mb;
    if(o.checkpoint_every)cfg.checkpoint_every_layers=*o.checkpoint_every;
    if(o.sample_step)cfg.sample_step_mm=*o.sample_step;
    if(o.contact_tol)cfg.contact_tol_mm=*o.contact_tol;
    if(o.collision_eps)cfg.collision_eps_mm=*o.collision_eps;
    if(o.point_distinct_eps)cfg.point_distinct_eps_mm=*o.point_distinct_eps;
    if(o.use_contour_features)cfg.extra["use_contour_features"]=true;
    if(o.contour_anchor_min_length){
        if(!(*o.contour_anchor_min_length>=0)||!std::isfinite(*o.contour_anchor_min_length))
            throw runtime_error("INVALID: --contour-anchor-min-length must be finite and nonnegative");
        cfg.extra["contour_anchor_min_length_mm"]=*o.contour_anchor_min_length;
    }
    if(o.contour_arc_candidate_min_length){
        if(!(*o.contour_arc_candidate_min_length>=0)||!std::isfinite(*o.contour_arc_candidate_min_length))
            throw runtime_error("INVALID: --contour-arc-min-length must be finite and nonnegative");
        cfg.extra["contour_arc_candidate_min_length_mm"]=*o.contour_arc_candidate_min_length;
    }
    if(o.contour_arc_candidate_min_radius){
        if(!(*o.contour_arc_candidate_min_radius>=0)||!std::isfinite(*o.contour_arc_candidate_min_radius))
            throw runtime_error("INVALID: --contour-arc-min-radius must be finite and nonnegative");
        cfg.extra["contour_arc_candidate_min_radius_mm"]=*o.contour_arc_candidate_min_radius;
    }
    if(o.no_contour_circle_contacts)cfg.extra["contour_circle_contacts"]=false;
    if(o.seed)cfg.seed=*o.seed;
    if(o.no_scad)cfg.produce_scad=false;
    if(!isfinite(cfg.time_budget_sec)||cfg.time_budget_sec<0)
        throw runtime_error("INVALID: time budget must be finite and nonnegative (0 is unlimited)");
    if(!(cfg.sample_step_mm>0))throw runtime_error("INVALID: sample step must be >0");
}
static int exit_code_for_error(const string&m){
    if(m.rfind("UNSUPPORTED",0)==0)return 3;
    if(m.rfind("CHECKPOINT",0)==0)return 4;
    if(m.rfind("INVALID",0)==0)return 2;
    return 1;
}
static void write_error_json(const string&dir,const string&msg,const string&input){
    try{fs::create_directories(dir);Json j(Json::Object{});j["schema"]="cavity-packer-error/v1";j["status"]="error";j["input_path"]=input;j["message"]=msg;j["exit_code"]=exit_code_for_error(msg);write_text_atomic((fs::path(dir)/"error.json").string(),json_dump(j,2));}catch(...){}
}
static void print_help(){
    cout<<"cavity-packer C++20 prototype\n"
        <<"Usage: cavity-packer --input FILE --output DIR [options]\n"
        <<"  --threads N                  worker threads (default 8; use 1 for reproducible order)\n"
        <<"  --time SECONDS               total search time budget (0 or omitted without input budget: unlimited)\n"
        <<"  --three-face                 exhaust rectangular layouts by three wide face contacts\n"
        <<"  --face-tiling                single-layer convex faces with contact-derived angle and XY\n"
        <<"  --beam-width N               global beam width\n"
        <<"  --max-candidates N           accepted candidates per expanded state\n"
        <<"  --probe-shortlist N          cheaply ranked type probes per state (0 = all types)\n"
        <<"  --multi-type-branch          expand up to --max-type-branches types with candidates\n"
        <<"  --retry-on-exhaustion        re-expand current parents with larger budgets if the beam empties after truncation\n"
        <<"  --retry-restart-from-root    on coverage-exhaustion retry, clear visited and restart from root with larger budgets\n"
        <<"  --retry-limit N              maximum coverage-retry rounds (default 32)\n"
        <<"  --retry-scale X              multiplier for retry budgets (default 2.0)\n"
        <<"  --max-type-branches N        shared node candidate budget across N type branches\n"
        <<"  --probe-attempt-budget N     global fair attempt budget per type probe\n"
        <<"  --expansion-attempt-budget N additional fair attempt budget for selected type continuation\n"
        <<"  --max-expansions N           expansion budget (0 unlimited)\n"
        <<"  --max-solutions N            number of complete schemes to collect\n"
        <<"  --hardest-first              static-order type-branch DFS; failed type is pruned only for current state\n"
        <<"  --hardest-first-mrv          use the dynamic minimum-remaining-candidate probe scheduler\n"
        <<"  --hardest-first-context-switch  async resumable context-switch search; no per-type candidate time cutoff\n"
        <<"  --hardest-first-seed FILE    optional partial face-layout-poses/v1 seed for warm-start diagnostics\n"
        <<"  --resume FILE                resume --hardest-first from a v2 checkpoint (DFS stack + candidate cursors)\n"
        <<"  --checkpoint FILE            output path for the v2 hardest-first checkpoint JSON\n"
        <<"  --checkpoint-every-sec N     timed v2 checkpoint interval (default 30; 0 disables timed saves)\n"
        <<"  --hardest-first-seconds N    alias for --time in hardest-first mode\n"
        <<"  --hardest-first-top-k N      static-difficulty shortlist probed per state (0 = all remaining; default 4)\n"
        <<"  --hardest-first-probe-candidates N  candidate-count cap per probe (default 16)\n"
        <<"  --hardest-first-batch N      append-only candidate continuation batch size (default: probe cap)\n"
        <<"  --hardest-first-progress-every-sec N  live progress interval (default 10.0)\n"
        <<"  --hardest-first-max-trials-per-frame N  heuristic cap on candidate trials per frame; 0 = exhaust (default 0)\n"
        <<"  --hardest-first-honor-phases  keep public/fixed/adjustable phase ordering (default: dynamic selection across all remaining)\n"
        <<"  --hardest-first-dynamic-branch-order  try the probed positive type branch with the fewest candidates first\n"
        <<"  --checkpoint FILE            checkpoint path (default OUTPUT/checkpoint.bin for face-tiling, otherwise checkpoint.json)\n"
        <<"  --checkpoint-every-sec N     face-tiling autosave interval (default 300, 0 disables timed saves)\n"
        <<"  --debug-profile             log exclusive phase timings for face-tiling depth-first search\n"
        <<"  --contact-events            derive poses from numbered contact equations (--face-tiling --no-checkpoint)\n"
        <<"  --contact-groups            solve one pose per fitted contact group with bottom support\n"
        <<"  --layout-seed FILE          start the contact-group layout graph from a face-layout-poses/v1 seed\n"
        <<"  --improve-after-solution    use the remaining time to seek lower lid lift (layout graph)\n"
        <<"  --internal-lns              persistent single-graph direction/LNS scheduler (implies --improve-after-solution)\n"
        <<"  --local-rect-cover          use precomputed inner rectangles for nominal three-face screening\n"
        <<"  --cavity-constraints        query forbidden translation regions without splitting free space\n"
        <<"  --largest-remaining-cavity-prune  per-cavity volume upper-bound prune for the largest remaining part\n"
        <<"  --largest-remaining-cavity-shape-prune  also compare cavity cross-section dimensions and available height\n"
        <<"  --largest-remaining-cavity-exact-prune  also test true polygons with no-fit regions and critical yaw events\n"
        <<"  --box-aabb-lookahead-prune   conservatively reject a child when the largest remaining box has no inner-cover-free placement\n"
        <<"  --candidate-reuse-probe      reuse locally unaffected sibling candidates (experimental)\n"
        <<"  --cavity-metrics             overlay opt-in exact-cavity diagnostics and phase timings\n"
        <<"  --cavity-line-localization   conservatively filter exact-prune support lines (default off)\n"
        <<"  --cavity-source-prescreen    conservatively skip impossible obstacle support-line sources (default off)\n"
        <<"  --ignore-type ID             DIAGNOSTIC: exclude a part type from search/completeness (repeatable)\n"
        <<"  --defer-type ID              give this type lower search priority (repeatable, geometric part batching)\n"
        <<"  --resume FILE                resume a checkpoint with the same input\n"
        <<"  --verify-layout FILE         check face-tiling poses against the input shapes\n"
        <<"  --probe-seed FILE            local probe: treat this partial layout as fixed seed\n"
        <<"  --probe-type ID              only probe candidate placements for this part type\n"
        <<"  --probe-seconds N            alias for --time in probe mode\n"
        <<"  --probe-release N            try releasing and reinserting nearby seed parts (default 0)\n"
        <<"  --backtrack-seed FILE       DFS over candidate poses from a partial seed\n"
        <<"  --backtrack-target ID       target missing type to place (repeatable)\n"
        <<"  --backtrack-release ID      existing seed type to release/reassign (repeatable)\n"
        <<"  --backtrack-seconds N       alias for --time in backtrack mode\n"
        <<"  --backtrack-max-candidates N optional hard cap for diagnostics; 0 = enumerate all candidates\n"
        <<"  --convert-checkpoint         read --resume and write a compact face-tiling checkpoint without searching\n"
        <<"  --reuse-adjusted-checkpoint  with --resume: reuse fixed/public phase boundary after adjustable-only edits\n"
        <<"  --no-checkpoint              disable checkpoint writes\n"
        <<"  --no-scad                    disable OpenSCAD preview\n"
        <<"  --preprocess                 convert raw mesh boxes and polyline outlines to primitive JSON\n"
        <<"  --preprocess-reference FILE  optional current-input JSON used for preprocessing comparison\n"
        <<"  --preprocess-tolerance N     polyline line/arc fit tolerance in mm (default 0.10)\n"
        <<"  --preprocess-box-fill-ratio N  minimum mesh-volume/bbox-volume ratio for a box (default 0.85)\n"
        <<"  --use-contour-features       use optional line/arc/circle annotations for candidate anchors\n"
        <<"  --contour-anchor-min-length N  minimum long-feature anchor length (default 2 mm)\n"
        <<"  --contour-arc-min-length N     ignore candidate arcs shorter than N (default 5 mm)\n"
        <<"  --contour-arc-min-radius N     ignore candidate arcs with radius < N (default 1 mm)\n"
        <<"  --no-contour-circle-contacts   disable exact whole-circle contact equations\n"
        <<"  --gpu-validation             enable explicit batched CUDA collision validation (GPU build)\n"
        <<"  --gpu-golden-test            run GPU-vs-CPU collision golden test and print JSON\n"
        <<"  --selftest                   run built-in rule tests and print JSON\n"
        <<"Geometry/candidate overrides: --sample-step --contact-tol --collision-eps --point-distinct-eps\n";
}

static void require_checkpoint_schema(const Json&cj){
    if(cj.at("schema").s()!="cavity-packer-checkpoint/v1")throw runtime_error("CHECKPOINT: unsupported or missing checkpoint schema");
    if(cj.at("candidate_policy_version").s()!=CANDIDATE_POLICY_VERSION)
        throw runtime_error("CHECKPOINT_STRATEGY_MISMATCH: candidate generation policy changed; this checkpoint must not be resumed under the new policy. Restart from root or use a checkpoint produced by the current policy.");
}
static void parse_phase_boundaries(const Problem&pb,const Json&arr,array<vector<State>,3>&out,string&why){
    if(!arr.is_arr())return;
    for(auto&e:arr.a()){
        int p=(int)llround(e.at("phase").n(-1));if(p<0||p>=3)continue;
        auto states=parse_state_array(pb,e.at("states"),why);if(!why.empty())return;
        out[(size_t)p]=move(states);
    }
}
static SearchConfig restore_full_checkpoint(const Json&cj,const Problem&pb,const CliOptions&opts,VisitedRegistry&visited,Stats&stats,SearchRunState&run,Json&info){
    require_checkpoint_schema(cj);
    SearchConfig cfg=parse_search_config(cj.at("config"));apply_runtime_overrides(cfg,opts);
    load_stats(cj.at("statistics"),stats);
    run.accumulated_time_sec=cj.at("search_time_sec").n(0);
    run.status=cj.at("search_status").s("running");
    run.search_complete=cj.at("search_complete").b(false);
    run.frontier_exhausted=cj.at("frontier_exhausted").b(false);
    run.coverage_incomplete=cj.at("coverage_incomplete").b(false);
    run.retry_rounds=(size_t)max(0.0,cj.has("retry_rounds")?cj.at("retry_rounds").n(0):0.0);
    string why;
    if(cj.at("solutions").is_arr()){
        for(auto&sj:cj.at("solutions").a()){Solution sol;if(!solution_from_json(pb,sj,cfg,sol,why))throw runtime_error("CHECKPOINT: stored solution failed validation: "+why);run.solutions.push_back(move(sol));}
    }
    run.local_states=parse_state_array(pb,cj.at("local_states"),why);if(!why.empty())throw runtime_error("CHECKPOINT: "+why);
    parse_phase_boundaries(pb,cj.at("phase_boundaries"),run.phase_boundaries,why);if(!why.empty())throw runtime_error("CHECKPOINT: "+why);
    vector<string> keys;
    if(!cj.at("visited_keys_base64").s().empty()){
        if(!decode_visited_bytes(cj.at("visited_keys_base64").s(),keys,why))throw runtime_error("CHECKPOINT: "+why);
        for(auto&k:keys)visited.insert_raw(k);
    }
    run.open_active=cj.at("open_layer_active").b(false);
    if(run.open_active){
        run.open_parents=parse_state_array(pb,cj.at("open_parents"),why);if(!why.empty())throw runtime_error("CHECKPOINT: "+why);
        run.open_children=parse_state_array(pb,cj.at("open_children"),why);if(!why.empty())throw runtime_error("CHECKPOINT: "+why);
    }else{
        run.frontier=parse_state_array(pb,cj.at("frontier"),why);if(!why.empty())throw runtime_error("CHECKPOINT: "+why);
    }
    // Ensure all restored frontier nodes are in the visited registry.
    auto ensure=[&](const vector<State>&v){for(auto&s:v)visited.insert_raw(s.key);};
    ensure(run.frontier);ensure(run.open_parents);ensure(run.open_children);for(auto&v:run.phase_boundaries)ensure(v);
    info=Json(Json::Object{});
    info["mode"]="resume_same_input";
    info["checkpoint_status"]=run.status;info["restored_solution_count"]=(int64_t)run.solutions.size();
    info["restored_visited_key_count"]=(int64_t)keys.size();info["restored_phase_boundary_states"]=Json(Json::Array{});
    for(int p=0;p<3;++p)info["restored_phase_boundary_states"].push_back((int64_t)run.phase_boundaries[p].size());
    return cfg;
}
static SearchConfig restore_adjusted_only_checkpoint(const Json&cj,const Problem&pb,const CliOptions&opts,VisitedRegistry&visited,Stats&stats,SearchRunState&run,Json&info){
    require_checkpoint_schema(cj);
    SearchConfig cfg=parse_search_config(cj.at("config"));apply_runtime_overrides(cfg,opts);
    // Reuse is safe only when every adjustable part is in the adjustable phase (index 2).
    for(auto&p:pb.parts)if(p.adjustable.present&&p.phase<2)throw runtime_error("UNSUPPORTED: --reuse-adjusted-checkpoint requires adjustable boxes to be in phase 3 (adjustable_boxes)");
    int reusePhase=pb.first_adjustable_phase;if(reusePhase<2)reusePhase=2;
    string why;array<vector<State>,3> oldBoundaries;
    parse_phase_boundaries(pb,cj.at("phase_boundaries"),oldBoundaries,why);if(!why.empty())throw runtime_error("CHECKPOINT: "+why);
    if(oldBoundaries[(size_t)reusePhase].empty())throw runtime_error("CHECKPOINT: checkpoint has no phase boundary for adjustable phase; cannot reuse without re-expanding fixed phases");
    auto boundary=oldBoundaries[(size_t)reusePhase];
    for(auto&s:boundary){
        if(s.phase!=reusePhase)throw runtime_error("CHECKPOINT: phase-boundary state has unexpected phase");
        for(auto&pl:s.placements)if(pb.parts[pl.type].phase>=reusePhase)throw runtime_error("CHECKPOINT: phase-boundary state already contains a later-phase placement");
    }
    // Restore earlier boundaries for audit/reuse.  If one cannot be parsed under the new
    // input, fail rather than silently mixing incompatible states.
    for(int p=0;p<reusePhase;++p){
        if(!oldBoundaries[(size_t)p].empty())run.phase_boundaries[(size_t)p]=oldBoundaries[(size_t)p];
    }
    run.phase_boundaries[(size_t)reusePhase]=boundary;
    run.frontier=boundary;run.open_active=false;run.open_parents.clear();run.open_children.clear();
    run.local_states.clear();run.solutions.clear();run.status="running";run.search_complete=false;run.accumulated_time_sec=0;
    for(auto&s:boundary)visited.insert_raw(s.key);
    stats.uniqueStates.store(boundary.size());
    info=Json(Json::Object{});
    info["mode"]="reuse_adjusted_only";
    info["fixed_input_hash_match"]=true;
    info["full_input_hash_match"]=false;
    info["reused_phase"]=reusePhase;
    info["reused_boundary_state_count"]=(int64_t)boundary.size();
    info["checkpoint_status_at_reuse"]=cj.at("search_status").s("");
    info["checkpoint_statistics_at_reuse"]=cj.at("statistics");
    info["note"]="Public/fixed-phase boundary states were reused. Old adjustable-phase solutions and visited keys were deliberately discarded.";
    return cfg;
}
static void update_final_peak(SearchRunState&run,const VisitedRegistry&visited,Stats&stats){
    size_t m=estimate_run_memory(run,visited);
    size_t prev=stats.peakMemoryBytes.load(memory_order_relaxed);
    while(m>prev&&!stats.peakMemoryBytes.compare_exchange_weak(prev,m,memory_order_relaxed)){}
    size_t pf=stats.peakFrontier.load(memory_order_relaxed);
    size_t now=max({run.frontier.size(),run.open_parents.size(),run.open_children.size(),run.local_states.size()});
    while(now>pf&&!stats.peakFrontier.compare_exchange_weak(pf,now,memory_order_relaxed)){}
}
#include "three_face.hpp"
#include "face_tiling.hpp"

#ifdef PACKER_ENABLE_GPU_VALIDATION
static Poly golden_rect(double x0,double y0,double x1,double y1){
    Poly p; p.outer={{x0,y0},{x1,y0},{x1,y1},{x0,y1}}; return p;
}
static Poly golden_rotated_rect(double cx,double cy,double w,double h,double angle){
    const double c=cos(angle),s=sin(angle);
    Poly p;
    for(auto [x,y] : {pair{-w*.5,-h*.5},pair{w*.5,-h*.5},pair{w*.5,h*.5},pair{-w*.5,h*.5}}) {
        p.outer.push_back({cx+c*x-s*y,cy+s*x+c*y});
    }
    return p;
}
static Poly golden_l_shape(double cx=0,double cy=0){
    Poly p; p.outer={{cx,cy},{cx+8,cy},{cx+8,cy+3},{cx+3,cy+3},
                     {cx+3,cy+9},{cx,cy+9}}; return p;
}
static Poly golden_holed_square(double cx=0,double cy=0){
    Poly p; p.outer={{cx,cy},{cx+10,cy},{cx+10,cy+10},{cx,cy+10}};
    p.holes.push_back({{cx+3,cy+3},{cx+7,cy+3},{cx+7,cy+7},{cx+3,cy+7}});
    return p;
}
static Poly golden_star(double cx,double cy,int points=125){
    Poly p;
    for(int i=0;i<2*points;++i){
        const double angle=2.0*3.141592653589793*i/(2*points);
        const double radius=(i&1)?6.0:10.0;
        p.outer.push_back({cx+radius*cos(angle),cy+radius*sin(angle)});
    }
    return p;
}
static gpu_validation::PolygonView golden_view(const Poly& p,bool complex){
    gpu_validation::PolygonView v;
    v.outer_points=reinterpret_cast<const double*>(p.outer.data());
    v.outer_count=static_cast<uint32_t>(p.outer.size());
    v.hole_count=static_cast<uint32_t>(p.holes.size());
    for(size_t i=0;i<p.holes.size();++i){
        v.holes[i].points=reinterpret_cast<const double*>(p.holes[i].data());
        v.holes[i].vertex_count=static_cast<uint32_t>(p.holes[i].size());
    }
    v.complex=complex;
    v.min_x=v.max_x=p.outer.front().x; v.min_y=v.max_y=p.outer.front().y;
    for(const auto& q:p.outer){
        v.min_x=min(v.min_x,q.x); v.max_x=max(v.max_x,q.x);
        v.min_y=min(v.min_y,q.y); v.max_y=max(v.max_y,q.y);
    }
    return v;
}
static bool golden_cpu_collision(const Poly& a,const Poly& b,bool complex){
    return complex ? face_tiling::sweep::overlap(a,b)
                   : face_tiling::Model::convex_overlap(a,b);
}
static int run_gpu_golden_test(){
    struct Case { string name; Poly a,b; bool complex; };
    vector<Case> cases;
    cases.push_back({"convex_overlap",golden_rect(0,0,10,10),golden_rect(5,5,15,15),false});
    cases.push_back({"convex_separated",golden_rect(0,0,10,10),golden_rect(11,0,21,10),false});
    cases.push_back({"convex_edge_touch",golden_rect(0,0,10,10),golden_rect(10,0,20,10),false});
    cases.push_back({"convex_vertex_touch",golden_rect(0,0,10,10),golden_rect(10,10,20,20),false});
    cases.push_back({"convex_containment",golden_rect(0,0,10,10),golden_rect(2,2,4,4),false});
    cases.push_back({"convex_rotated_cross",golden_rotated_rect(0,0,10,3,.4),
                     golden_rotated_rect(0,0,3,10,1.1),false});
    cases.push_back({"concave_overlap",golden_l_shape(),golden_l_shape(2,1),true});
    cases.push_back({"concave_contained",golden_l_shape(),golden_l_shape(1,1),true});
    cases.push_back({"concave_edge_touch",golden_l_shape(),golden_l_shape(8,0),true});
    cases.push_back({"holed_overlap",golden_holed_square(),golden_holed_square(5,5),true});
    cases.push_back({"inside_hole_clear",golden_holed_square(),golden_rect(4,4,6,6),true});
    cases.push_back({"hole_ring_crossing",golden_holed_square(),golden_rect(2,2,8,8),true});
    cases.push_back({"identical_concave",golden_l_shape(),golden_l_shape(),true});
    cases.push_back({"identical_holed",golden_holed_square(),golden_holed_square(),true});
    cases.push_back({"large_general_pair",golden_star(0,0),golden_star(3,2),true});
    std::mt19937_64 rng(0x5eed1234ULL);
    std::uniform_real_distribution<double> angle(-3.141592653589793,3.141592653589793);
    std::uniform_real_distribution<double> delta(-12.,12.);
    for(int i=0;i<120;++i){
        const Poly a=golden_rotated_rect(0,0,4+rng()%9,3+rng()%8,angle(rng));
        const Poly b=golden_rotated_rect(delta(rng),delta(rng),4+rng()%9,3+rng()%8,angle(rng));
        cases.push_back({"random_convex_"+to_string(i),a,b,false});
    }
    for(int i=0;i<120;++i){
        Poly a=golden_l_shape();
        Poly b=golden_l_shape(delta(rng),delta(rng));
        if(i&1){ b=golden_holed_square(delta(rng),delta(rng)); }
        cases.push_back({"random_general_"+to_string(i),a,b,true});
    }
    Json::Array failures;
    int checked=0,matched=0,unsupported=0,errors=0;
    for(const auto& c:cases){
        const bool cpu=golden_cpu_collision(c.a,c.b,c.complex);
        auto va=golden_view(c.a,c.complex);
        auto vb=golden_view(c.b,c.complex);
        std::string err;
        const auto outcome=gpu_validation::validate_candidate(va,&vb,1,&err);
        if(outcome==gpu_validation::Outcome::unsupported){++unsupported;continue;}
        if(outcome==gpu_validation::Outcome::error){
            ++errors;
            failures.push_back(Json::Object{{"case",c.name},{"error",err}});
            continue;
        }
        const bool gpu=outcome==gpu_validation::Outcome::collision;
        ++checked;
        if(cpu==gpu) ++matched;
        else failures.push_back(Json::Object{{"case",c.name},{"cpu_collision",cpu},
                                             {"gpu_collision",gpu}});
    }
    Json out(Json::Object{});
    out["schema"]="cavity-packer-gpu-golden-test/v1";
    out["cases_total"]=(int64_t)cases.size();
    out["cases_checked"]=(int64_t)checked;
    out["matched"]=(int64_t)matched;
    out["unsupported"]=(int64_t)unsupported;
    out["errors"]=(int64_t)errors;
    out["failures"]=move(failures);
    out["passed"]=failures.empty() && unsupported==0 && errors==0;
    out["stats"]=JsonParser(gpu_validation::stats_json(false)).parse();
    cout<<json_dump(out,2)<<"\n"<<flush;
    return out["passed"].b()?0:1;
}
#endif

#include "preprocess.hpp"

int main(int argc,char**argv){
    CliOptions opts;
    try{opts=parse_cli(argc,argv);}catch(const exception&e){cerr<<e.what()<<"\n";return 2;}
    if(opts.help){print_help();return 0;}
#ifdef PACKER_ENABLE_GPU_VALIDATION
    if(opts.gpu_golden_test){
        setenv("PACKER_GPU_MIN_BATCH_JOBS","1",1);
        setenv("PACKER_GPU_MIN_BATCH_PAIRS","1",1);
        std::string gpu_error;
        if(!gpu_validation::initialize(gpu_error)){
            cerr<<"GPU_INIT: "<<gpu_error<<"\n";
            return 1;
        }
        return run_gpu_golden_test();
    }
    if(opts.gpu_validation){
        std::string gpu_error;
        if(!gpu_validation::initialize(gpu_error)){
            cerr<<"GPU_INIT: "<<gpu_error<<"\n";
            return 1;
        }
    }
#else
    if(opts.gpu_golden_test || opts.gpu_validation){
        cerr<<"UNSUPPORTED: --gpu-validation/--gpu-golden-test require a build-gpu.sh binary\n";
        return 3;
    }
#endif
    if(opts.selftest){
        Json r=run_selftests();int fails=0;for(auto&x:r.a())if(!x.at("passed").b())++fails;
        Json out(Json::Object{});out["schema"]="cavity-packer-selftest/v1";out["tests"]=r;out["failures"]=fails;out["passed"]=(fails==0);
        cout<<json_dump(out,2)<<"\n";return fails?1:0;
    }
    if(opts.input.empty()||opts.output.empty()){
        cerr<<"INVALID: --input FILE and --output DIR are required (use --help)\n";return 2;
    }
    string outdir=opts.output;
    string checkpointPath=opts.no_checkpoint?string{}:(opts.checkpoint.empty()?
        (fs::path(outdir)/(opts.face_tiling ? "checkpoint.bin" : "checkpoint.json")).string():opts.checkpoint);
    try{
        fs::create_directories(outdir);
        Json raw=parse_json_file(opts.input);
        if (opts.preprocess) {
            Json report=packing_preprocess::run(raw,opts,outdir);
            return report.at("summary").at("unsupported_parts").n(0)>0 ? 1 : 0;
        }
        if(opts.three_face&&opts.face_tiling) throw runtime_error("INVALID: choose one face-search mode");
        if(opts.internal_lns) {
            if(!opts.face_tiling || !opts.contact_groups)
                throw runtime_error("INVALID: --internal-lns requires --face-tiling --contact-groups");
            if(!opts.resume.empty() || opts.convert_checkpoint ||
               !opts.verify_layout.empty() || !opts.probe_seed.empty() ||
               !opts.backtrack_seed.empty() || opts.hardest_first)
                throw runtime_error("INVALID: --internal-lns requires a fresh search and cannot be combined with resume/convert/verify/probe/backtrack/hardest-first");
            opts.improve_after_solution=true;
        }
        if(opts.improve_after_solution && (!opts.face_tiling || !opts.contact_groups))
            throw runtime_error("INVALID: --improve-after-solution requires --face-tiling --contact-groups");
        if(opts.contact_events && (!opts.face_tiling || !opts.no_checkpoint || !opts.resume.empty() ||
           opts.convert_checkpoint || opts.hardest_first || !opts.probe_seed.empty() ||
           !opts.backtrack_seed.empty() || !opts.verify_layout.empty()))
            throw runtime_error("INVALID: --contact-events requires a new --face-tiling --no-checkpoint run");
        if(!opts.layout_seed.empty() &&
           (!opts.face_tiling || !opts.contact_groups || !opts.resume.empty() ||
            opts.convert_checkpoint || !opts.verify_layout.empty() || opts.hardest_first ||
            !opts.probe_seed.empty() || !opts.backtrack_seed.empty()))
            throw runtime_error("INVALID: --layout-seed requires --face-tiling --contact-groups and cannot be combined with resume/verify/probe/backtrack/hardest-first/convert");
        if(!opts.verify_layout.empty() && (!opts.face_tiling || !opts.resume.empty() || opts.convert_checkpoint))
            throw runtime_error("INVALID: --verify-layout requires --face-tiling and no checkpoint input");
        if(!opts.probe_seed.empty() &&
           (!opts.face_tiling || !opts.resume.empty() || !opts.verify_layout.empty() || opts.convert_checkpoint))
            throw runtime_error("INVALID: --probe-seed requires --face-tiling, no --resume, and no --verify-layout");
        if(!opts.probe_type.empty() && opts.probe_seed.empty())
            throw runtime_error("INVALID: --probe-type requires --probe-seed");
        if(opts.probe_seconds && opts.probe_seed.empty())
            throw runtime_error("INVALID: --probe-seconds requires --probe-seed");
        if(opts.probe_release && opts.probe_seed.empty())
            throw runtime_error("INVALID: --probe-release requires --probe-seed");
        if(!opts.backtrack_seed.empty() &&
           (!opts.face_tiling || !opts.resume.empty() || !opts.verify_layout.empty() ||
            !opts.probe_seed.empty() || opts.convert_checkpoint))
            throw runtime_error("INVALID: --backtrack-seed requires --face-tiling and cannot be combined with resume/probe/verify/convert");
        if(!opts.backtrack_targets.empty() && opts.backtrack_seed.empty())
            throw runtime_error("INVALID: --backtrack-target requires --backtrack-seed");
        if(!opts.backtrack_release.empty() && opts.backtrack_seed.empty())
            throw runtime_error("INVALID: --backtrack-release requires --backtrack-seed");
        if(opts.backtrack_seconds && opts.backtrack_seed.empty())
            throw runtime_error("INVALID: --backtrack-seconds requires --backtrack-seed");
        if(opts.backtrack_max_candidates && opts.backtrack_seed.empty())
            throw runtime_error("INVALID: --backtrack-max-candidates requires --backtrack-seed");
        const bool any_hardest_first_sub=
            opts.hardest_first_seconds.has_value() || opts.hardest_first_top_k.has_value() ||
            opts.hardest_first_probe_candidates.has_value() || opts.hardest_first_batch.has_value() ||
            opts.hardest_first_max_trials_per_frame.has_value() ||
            opts.hardest_first_progress_every_sec.has_value() || opts.hardest_first_dynamic_branch_order ||
            !opts.hardest_first_seed.empty();
        if(any_hardest_first_sub && !opts.hardest_first)
            throw runtime_error("INVALID: --hardest-first-* suboptions require --hardest-first");
        if(opts.hardest_first_mrv && !opts.hardest_first)
            throw runtime_error("INVALID: --hardest-first-mrv requires --hardest-first");
        if(opts.hardest_first_context_switch && !opts.hardest_first)
            throw runtime_error("INVALID: --hardest-first-context-switch requires --hardest-first");
        if(opts.hardest_first &&
           (!opts.face_tiling || !opts.verify_layout.empty() ||
            !opts.probe_seed.empty() || !opts.backtrack_seed.empty() || opts.convert_checkpoint))
            throw runtime_error("INVALID: --hardest-first requires --face-tiling and cannot be combined with probe/backtrack/verify/convert; use --resume for a v2 checkpoint or --hardest-first-seed for a warm-start layout");
        if(opts.hardest_first && !opts.resume.empty() && !opts.hardest_first_seed.empty())
            throw runtime_error("INVALID: --hardest-first cannot combine --resume with --hardest-first-seed");
        if(opts.convert_checkpoint && (!opts.face_tiling || opts.resume.empty() || checkpointPath.empty()))
            throw runtime_error("INVALID: --convert-checkpoint requires --face-tiling, --resume and a checkpoint output");
        if((opts.cavity_metrics || opts.cavity_line_localization ||
            opts.cavity_source_prescreen) &&
           (!opts.face_tiling || !opts.largest_remaining_cavity_exact_prune))
            throw runtime_error("INVALID: cavity metrics/line-localization/source-prescreen require --face-tiling --largest-remaining-cavity-exact-prune");
        const auto mode_time=opts.probe_seconds ? opts.probe_seconds
            : opts.backtrack_seconds ? opts.backtrack_seconds : opts.hardest_first_seconds;
        if (mode_time && opts.time_sec)
            throw runtime_error("INVALID: set the time budget once with --time or its mode-specific alias");
        if (mode_time) opts.time_sec=mode_time;
        Problem pb=parse_problem(raw,opts.input,!(opts.three_face||opts.face_tiling));
        // The face-tiling Model reads these candidate-generation switches from
        // cfg.extra during construction, which happens inside run().  Apply the
        // CLI overrides to the Problem before constructing any Model/worker.
        if(opts.use_contour_features)pb.cfg.extra["use_contour_features"]=true;
        if(opts.contour_anchor_min_length){
            if(!(*opts.contour_anchor_min_length>=0)||!std::isfinite(*opts.contour_anchor_min_length))
                throw runtime_error("INVALID: --contour-anchor-min-length must be finite and nonnegative");
            pb.cfg.extra["contour_anchor_min_length_mm"]=*opts.contour_anchor_min_length;
        }
        if(opts.contour_arc_candidate_min_length){
            if(!(*opts.contour_arc_candidate_min_length>=0)||!std::isfinite(*opts.contour_arc_candidate_min_length))
                throw runtime_error("INVALID: --contour-arc-min-length must be finite and nonnegative");
            pb.cfg.extra["contour_arc_candidate_min_length_mm"]=*opts.contour_arc_candidate_min_length;
        }
        if(opts.contour_arc_candidate_min_radius){
            if(!(*opts.contour_arc_candidate_min_radius>=0)||!std::isfinite(*opts.contour_arc_candidate_min_radius))
                throw runtime_error("INVALID: --contour-arc-min-radius must be finite and nonnegative");
            pb.cfg.extra["contour_arc_candidate_min_radius_mm"]=*opts.contour_arc_candidate_min_radius;
        }
        if(opts.no_contour_circle_contacts)pb.cfg.extra["contour_circle_contacts"]=false;
        if(opts.box_aabb_lookahead_prune)pb.cfg.extra["box_aabb_lookahead_prune"]=true;
        if(opts.candidate_reuse_probe)pb.cfg.extra["candidate_reuse_probe"]=true;
        if(opts.internal_lns)pb.cfg.extra["layout_graph_internal_lns"]=true;
        // The input-config form of internal LNS also implies an ongoing
        // improvement search; otherwise record_solution would stop after the
        // seed incumbent by design.
        if(pb.cfg.extra.at("layout_graph_internal_lns").b(false))
            pb.cfg.extra["improve_after_solution"]=true;
        if(opts.face_tiling)return face_tiling::run(pb,opts,checkpointPath);
        if(opts.debug_profile)throw runtime_error("INVALID: --debug-profile requires --face-tiling");
        if(opts.local_rect_cover)throw runtime_error("INVALID: --local-rect-cover requires --face-tiling");
        if(opts.cavity_constraints)throw runtime_error("INVALID: --cavity-constraints requires --face-tiling");
        if(opts.largest_remaining_cavity_prune || opts.largest_remaining_cavity_shape_prune ||
           opts.largest_remaining_cavity_exact_prune)
            throw runtime_error("INVALID: largest remaining cavity pruning requires --face-tiling");
        if(opts.box_aabb_lookahead_prune)
            throw runtime_error("INVALID: --box-aabb-lookahead-prune requires --face-tiling");
        if(opts.candidate_reuse_probe)
            throw runtime_error("INVALID: --candidate-reuse-probe requires --face-tiling");
        if(!opts.defer_types.empty())throw runtime_error("INVALID: --defer-type requires --face-tiling");
        if(opts.three_face)return three_face::run(pb,opts,checkpointPath);
        if(!opts.ignore_types.empty()&&!opts.resume.empty())
            throw runtime_error("INVALID: --ignore-type is a diagnostic-only mode and cannot be combined with --resume");
        for(const auto&ign:opts.ignore_types){
            bool found=false;
            for(auto&pt:pb.parts)if(pt.id==ign){
                if(pt.quantity>0)pb.limitations.push_back("DIAGNOSTIC ignore-type: "+ign+" quantity "+to_string(pt.quantity)+" excluded from search, collisions, contacts and completeness; this is not a complete-inventory result.");
                pt.quantity=0;pb.ignored_type_ids.push_back(ign);found=true;break;
            }
            if(!found)throw runtime_error("INVALID: --ignore-type unknown type id '"+ign+"'");
        }
        SearchConfig cfg=pb.cfg;apply_runtime_overrides(cfg,opts);
        Stats stats;VisitedRegistry visited;SearchRunState run;Json resumeInfo(Json::Object{});
        bool runSearch=true;
        if(!opts.resume.empty()){
            Json cj=parse_json_file(opts.resume);
            require_checkpoint_schema(cj);
            string fullHash=cj.at("full_input_hash").s();string fixedHash=cj.at("fixed_input_hash").s();
            bool fullMatch=fullHash==pb.full_hash;
            bool fixedMatch=fixedHash==pb.fixed_hash;
            if(fullMatch){
                cfg=restore_full_checkpoint(cj,pb,opts,visited,stats,run,resumeInfo);
                bool completeAtLoad=run.search_complete&&run.frontier.empty()&&!run.open_active;
                bool exhaustedAtLoad=run.frontier_exhausted&&run.frontier.empty()&&!run.open_active;
                runSearch=!(completeAtLoad||exhaustedAtLoad);
                if(!runSearch)resumeInfo["note"]=completeAtLoad
                    ?"Checkpoint frontier was already exhausted; no re-expansion was performed."
                    :"Checkpoint beam/probe frontier was already exhausted with incomplete coverage; no re-expansion was performed.";
            }else if(opts.reuse_adjusted_checkpoint&&fixedMatch){
                cfg=restore_adjusted_only_checkpoint(cj,pb,opts,visited,stats,run,resumeInfo);
                runSearch=true;
            }else{
                string why;
                if(!fixedMatch)why="fixed/public-phase input hash differs; a checkpoint cannot be reused after geometry or fixed-constraint changes";
                else why="full input hash differs; pass --reuse-adjusted-checkpoint only when the edit is confined to adjustable phase parts";
                throw runtime_error("CHECKPOINT_INPUT_MISMATCH: "+why);
            }
        }else{
            State st=make_start_state(pb);
            if(!visited.try_register(st.key,st.hash))throw runtime_error("INTERNAL: start state not unique");
            stats.uniqueStates.store(1);
            run.accumulated_time_sec=0;
            run.frontier.push_back(st);
            if(st.phase>=0&&st.phase<3)run.phase_boundaries[(size_t)st.phase].push_back(st);
            resumeInfo["mode"]="fresh";
            resumeInfo["note"]="No checkpoint loaded; a new state graph search was started.";
        }
        if(runSearch){
            SearchBudget budget(cfg.time_budget_sec,cfg.max_expansions);
            run_search(pb,cfg,budget,visited,stats,run,checkpointPath,!opts.no_checkpoint);
            run.accumulated_time_sec+=budget.elapsed();
        }
        update_final_peak(run,visited,stats);
        Json result=make_result_json(pb,cfg,stats,run,run.accumulated_time_sec,checkpointPath,resumeInfo);
#ifdef PACKER_ENABLE_GPU_VALIDATION
        if(opts.gpu_validation)
            result["gpu_validation"]=JsonParser(gpu_validation::stats_json(false)).parse();
#endif
        write_text_atomic((fs::path(outdir)/"result.json").string(),json_dump(result,2));
        Json loc(Json::Object{});loc["schema"]="cavity-packer-local-states/v1";loc["local_states"]=result["local_states"];loc["statistics"]=result["statistics"];write_text_atomic((fs::path(outdir)/"local_states.json").string(),json_dump(loc,2));
        write_human_summary(pb,cfg,stats,run,run.accumulated_time_sec,outdir,checkpointPath,resumeInfo);
        if(cfg.produce_scad)write_scad_outputs(pb,run,outdir);
        cout<<"status="<<run.status<<"\n";
        cout<<"complete_schemes_found="<<run.solutions.size()<<"\n";
        cout<<"unique_states="<<stats.uniqueStates.load()<<" duplicate_hits="<<stats.duplicateHits.load()<<"\n";
        cout<<"runtime_sec="<<fixed<<setprecision(3)<<run.accumulated_time_sec<<"\n";
        cout<<"result="<<(fs::path(outdir)/"result.json").string()<<"\n";
        cout<<"summary="<<(fs::path(outdir)/"summary.txt").string()<<"\n";
        if(!checkpointPath.empty())cout<<"checkpoint="<<checkpointPath<<"\n";
        if(cfg.produce_scad)cout<<"preview="<<(fs::path(outdir)/"preview.scad").string()<<"\n";
        return 0;
    }catch(const exception&e){
        string msg=e.what();
        write_error_json(outdir,msg,opts.input);
        cerr<<msg<<"\n";
        return exit_code_for_error(msg);
    }
}
