// Standalone DirectCompute benchmark. The search builds the corpus on the CPU.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX 1
#include <windows.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#undef far
#undef near
#include <barrier>
#include <optional>
#include <vector>

struct Poly;
struct Vec2;
namespace face_tiling { struct Tile; }
namespace face_tiling::cavity_filter { struct Window; }
namespace face_tiling::cavity_nofit { struct Line; struct Budget; enum class Result; }
static void capture_cover(const Poly&,const Poly&,const Vec2&,const Vec2&,double,double);
static void capture_polynomial_pose(const Poly&,const Vec2&,double,double);
static void capture_collision_pair(const face_tiling::Tile&,const face_tiling::Tile&,bool);
static void capture_polynomial_branch(const std::vector<face_tiling::Tile>&);
static void capture_nofit_lines(const std::vector<face_tiling::cavity_nofit::Line>&);
#define PACKER_BENCH_CAPTURE_NOFIT_LINES(lines) capture_nofit_lines(lines)
#define PACKER_BENCH_CAPTURE_MOVING_COVER(local, poly, bounds, c, s) capture_cover(local,poly,(bounds).lo,(bounds).hi,c,s)
#define PACKER_BENCH_CAPTURE_POLYNOMIAL_POSE(poly, origin, c, s) capture_polynomial_pose(poly,origin,c,s)
#define PACKER_BENCH_CAPTURE_COLLISION_PAIR(tile, placed, complex) capture_collision_pair(tile,placed,complex)
#define PACKER_BENCH_CAPTURE_POLYNOMIAL_BRANCH(prior) capture_polynomial_branch(prior)
#define main cavity_packer_cli_main
#include "../src/main.cpp"
#undef main
#undef PACKER_BENCH_CAPTURE_MOVING_COVER
#undef PACKER_BENCH_CAPTURE_POLYNOMIAL_POSE
#undef PACKER_BENCH_CAPTURE_COLLISION_PAIR
#undef PACKER_BENCH_CAPTURE_POLYNOMIAL_BRANCH
#undef PACKER_BENCH_CAPTURE_NOFIT_LINES

using namespace face_tiling;
using cavity_filter::Window;
using Clock=chrono::steady_clock;

struct CoverJob { const Poly* local; Poly poly; Window bounds; double c,s; };
static vector<CoverJob> corpus;
static size_t sample_limit=0, sample_counter=0;

static void capture_cover(const Poly& local,const Poly& poly,const Vec2& lo,const Vec2& hi,double c,double s) {
    if (corpus.size()<sample_limit && sample_counter++%7==0) corpus.push_back({&local,poly,{lo,hi},c,s});
}

static void collect(const Model& model,const Json& snapshot) {
    const Layout prior=model.decode(snapshot.at("deepest_partial"));
    vector<size_t> filled(model.shapes.size());
    for (const auto& tile : prior) ++filled[tile.type];
    for (size_t type : model.lazy_type_order) {
        if (filled[type]>=static_cast<size_t>(model.input.parts[type].quantity)) continue;
        sample_limit=corpus.size()+24;
        sample_counter=0;
        CavityMemo memo;
        PlacementCursor cursor;
        cursor.single_type=true;
        cursor.after[0]=model.part_priority[type];
        const auto deadline=Clock::now()+chrono::milliseconds(300);
        uint64_t equations=0;
        while (corpus.size()<sample_limit && !cursor.finished && Clock::now()<deadline) {
            model.placements(prior,equations,deadline,nullptr,nullptr,false,&cursor,deadline,&memo);
            if (!model.batch_by_part) break;
            cursor.after[0]=model.part_priority[type];
        }
    }
}

static constexpr size_t strip_count=8, max_ranges=16;
struct SpanRange { double left,right; };
struct StripResult { uint32_t count,padding; array<SpanRange,max_ranges> spans; };
static_assert(sizeof(sweep::Edge)==32 && sizeof(SpanRange)==16 && sizeof(StripResult)==264);

struct Batch {
    vector<sweep::Edge> edges;
    vector<SpanRange> intervals;
    vector<array<uint32_t,4>> strips;
    vector<array<double,strip_count+1>> boundaries;
};

static Batch prepare(const vector<CoverJob>& jobs) {
    Batch batch;
    for (const auto& job : jobs) {
        const auto edge_begin=static_cast<uint32_t>(batch.edges.size());
        auto& strips=batch.boundaries.emplace_back();
        vector<double> levels{job.bounds.lo.y,job.bounds.hi.y};
        for (size_t i=0;i<=strip_count;++i)
            strips[i]=job.bounds.lo.y+(job.bounds.hi.y-job.bounds.lo.y)*i/strip_count;
        levels.insert(levels.end(),strips.begin(),strips.end());
        for (auto [a,b] : all_edges(job.poly)) {
            if (b.y<a.y) swap(a,b);
            if (b.y-a.y<=1e-10) continue;
            batch.edges.push_back({a.y,b.y,a.x,(b.x-a.x)/(b.y-a.y)});
            levels.push_back(a.y);
            levels.push_back(b.y);
        }
        sort(batch.edges.begin()+edge_begin,batch.edges.end(),[](const auto& a,const auto& b) {return a.low<b.low;});
        const auto edge_end=static_cast<uint32_t>(batch.edges.size());
        sort(levels.begin(),levels.end());
        levels.erase(unique(levels.begin(),levels.end()),levels.end());
        array<vector<SpanRange>,strip_count> intervals;
        for (size_t i=1;i<levels.size();++i) {
            const double lo=levels[i-1],hi=levels[i];
            if (hi-lo<=1e-10) continue;
            const size_t strip=upper_bound(strips.begin(),strips.end(),(lo+hi)*.5)-strips.begin()-1;
            if (strip<strip_count) intervals[strip].push_back({lo,hi});
        }
        for (const auto& list : intervals) {
            batch.strips.push_back({edge_begin,edge_end,static_cast<uint32_t>(batch.intervals.size()),
                                    static_cast<uint32_t>(list.size())});
            batch.intervals.insert(batch.intervals.end(),list.begin(),list.end());
        }
    }
    return batch;
}

template<class T> struct Release {
    void operator()(T* ptr) const {if (ptr) ptr->Release();}
};
template<class T> using Com=unique_ptr<T,Release<T>>;

struct CompactRootRecord {
    uint32_t ij=0;
    uint32_t k_flags=0;
    double angle=0;
};
static_assert(sizeof(CompactRootRecord)==16);
static_assert(offsetof(CompactRootRecord,angle)==8);

static void require(HRESULT result,const char* operation) {
    if (FAILED(result)) throw runtime_error(string(operation)+" failed, HRESULT "+to_string(result));
}

class Compute {
    Com<ID3D11Device> device;
    Com<ID3D11DeviceContext> context;
    Com<ID3D11ComputeShader> shader;
    struct BatchCache {
        UINT capacity=0;
        Com<ID3D11Buffer> output,staging;
        Com<ID3D11UnorderedAccessView> uav;
        Com<ID3D11Query> period,begin,end;
    };
    mutable BatchCache batch_cache;
    struct CompactCache {
        UINT capacity_records=0;
        Com<ID3D11Buffer> output,staging,counter,counter_staging;
        Com<ID3D11UnorderedAccessView> output_uav,counter_uav;
    };
    mutable CompactCache compact_cache;

    Com<ID3D11Buffer> buffer(UINT bytes,D3D11_USAGE usage,UINT bind,UINT access,UINT misc,
                             UINT stride=0,const void* data=nullptr) const {
        D3D11_BUFFER_DESC desc{bytes,usage,bind,access,misc,stride};
        D3D11_SUBRESOURCE_DATA init{data,0,0};
        ID3D11Buffer* raw=nullptr;
        require(device->CreateBuffer(&desc,data ? &init : nullptr,&raw),"CreateBuffer");
        return Com<ID3D11Buffer>(raw);
    }

    template<class T> Com<ID3D11ShaderResourceView> input(const vector<T>& data,bool structured) const {
        const UINT bytes=static_cast<UINT>(data.size()*sizeof(T));
        auto storage=buffer(bytes,D3D11_USAGE_IMMUTABLE,D3D11_BIND_SHADER_RESOURCE,0,
                            structured ? D3D11_RESOURCE_MISC_BUFFER_STRUCTURED : D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS,
                            structured ? sizeof(T) : 0,data.data());
        D3D11_SHADER_RESOURCE_VIEW_DESC desc{};
        desc.Format=structured ? DXGI_FORMAT_UNKNOWN : DXGI_FORMAT_R32_TYPELESS;
        desc.ViewDimension=structured ? D3D11_SRV_DIMENSION_BUFFER : D3D11_SRV_DIMENSION_BUFFEREX;
        if (structured) desc.Buffer.NumElements=static_cast<UINT>(data.size());
        else { desc.BufferEx.NumElements=bytes/4; desc.BufferEx.Flags=D3D11_BUFFEREX_SRV_FLAG_RAW; }
        ID3D11ShaderResourceView* raw=nullptr;
        require(device->CreateShaderResourceView(storage.get(),&desc,&raw),"CreateShaderResourceView");
        return Com<ID3D11ShaderResourceView>(raw);
    }

    template<class T> Com<ID3D11Buffer> upload_storage(const vector<T>& data,bool structured) const {
        const UINT bytes=static_cast<UINT>(data.size()*sizeof(T));
        return buffer(bytes,D3D11_USAGE_IMMUTABLE,D3D11_BIND_SHADER_RESOURCE,0,
                      structured ? D3D11_RESOURCE_MISC_BUFFER_STRUCTURED : D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS,
                      structured ? sizeof(T) : 0,data.data());
    }

    Com<ID3D11ShaderResourceView> raw_subview(ID3D11Buffer* storage,UINT first_uint,UINT count_uint) const {
        D3D11_SHADER_RESOURCE_VIEW_DESC desc{};
        desc.Format=DXGI_FORMAT_R32_TYPELESS;
        desc.ViewDimension=D3D11_SRV_DIMENSION_BUFFEREX;
        desc.BufferEx.FirstElement=first_uint;
        desc.BufferEx.NumElements=count_uint;
        desc.BufferEx.Flags=D3D11_BUFFEREX_SRV_FLAG_RAW;
        ID3D11ShaderResourceView* raw=nullptr;
        if (FAILED(device->CreateShaderResourceView(storage,&desc,&raw)))
            return Com<ID3D11ShaderResourceView>{};
        return Com<ID3D11ShaderResourceView>(raw);
    }

    void ensure_batch_cache(UINT bytes) const {
        bytes=max(bytes,4u);
        if (bytes>batch_cache.capacity) {
            const UINT capacity=max(bytes,1u<<20);
            batch_cache.output=buffer(capacity,D3D11_USAGE_DEFAULT,D3D11_BIND_UNORDERED_ACCESS,0,
                                      D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS);
            batch_cache.staging=buffer(capacity,D3D11_USAGE_STAGING,0,D3D11_CPU_ACCESS_READ,0);
            D3D11_UNORDERED_ACCESS_VIEW_DESC desc{};
            desc.Format=DXGI_FORMAT_R32_TYPELESS;
            desc.ViewDimension=D3D11_UAV_DIMENSION_BUFFER;
            desc.Buffer.NumElements=capacity/4;
            desc.Buffer.Flags=D3D11_BUFFER_UAV_FLAG_RAW;
            ID3D11UnorderedAccessView* raw=nullptr;
            require(device->CreateUnorderedAccessView(batch_cache.output.get(),&desc,&raw),
                    "CreateUnorderedAccessView");
            batch_cache.uav.reset(raw);
            batch_cache.capacity=capacity;
        }
        auto make_query=[&](D3D11_QUERY type) {
            D3D11_QUERY_DESC desc{type,0};
            ID3D11Query* raw=nullptr;
            require(device->CreateQuery(&desc,&raw),"Create timestamp query");
            return Com<ID3D11Query>(raw);
        };
        if (!batch_cache.period) {
            batch_cache.period=make_query(D3D11_QUERY_TIMESTAMP_DISJOINT);
            batch_cache.begin=make_query(D3D11_QUERY_TIMESTAMP);
            batch_cache.end=make_query(D3D11_QUERY_TIMESTAMP);
        }
    }

    void ensure_compact_cache(UINT records) const {
        records=max(records,1u);
        if (records>compact_cache.capacity_records) {
            const UINT capacity=records;
            const UINT bytes=capacity*sizeof(CompactRootRecord);
            D3D11_BUFFER_DESC desc{};
            desc.ByteWidth=bytes;
            desc.Usage=D3D11_USAGE_DEFAULT;
            desc.BindFlags=D3D11_BIND_UNORDERED_ACCESS;
            desc.MiscFlags=D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
            ID3D11Buffer* raw_output=nullptr;
            require(device->CreateBuffer(&desc,nullptr,&raw_output),"Create compact output buffer");
            compact_cache.output.reset(raw_output);
            D3D11_UNORDERED_ACCESS_VIEW_DESC uav_desc{};
            uav_desc.Format=DXGI_FORMAT_R32_TYPELESS;
            uav_desc.ViewDimension=D3D11_UAV_DIMENSION_BUFFER;
            uav_desc.Buffer.NumElements=bytes/4u;
            uav_desc.Buffer.Flags=D3D11_BUFFER_UAV_FLAG_RAW;
            ID3D11UnorderedAccessView* raw_uav=nullptr;
            require(device->CreateUnorderedAccessView(compact_cache.output.get(),&uav_desc,&raw_uav),
                    "Create compact output UAV");
            compact_cache.output_uav.reset(raw_uav);
            D3D11_BUFFER_DESC staging_desc{};
            staging_desc.ByteWidth=bytes;
            staging_desc.Usage=D3D11_USAGE_STAGING;
            staging_desc.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
            ID3D11Buffer* raw_staging=nullptr;
            require(device->CreateBuffer(&staging_desc,nullptr,&raw_staging),"Create compact staging buffer");
            compact_cache.staging.reset(raw_staging);
            D3D11_BUFFER_DESC counter_desc{};
            counter_desc.ByteWidth=4;
            counter_desc.Usage=D3D11_USAGE_DEFAULT;
            counter_desc.BindFlags=D3D11_BIND_UNORDERED_ACCESS;
            counter_desc.MiscFlags=D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
            ID3D11Buffer* raw_counter=nullptr;
            require(device->CreateBuffer(&counter_desc,nullptr,&raw_counter),"Create compact counter buffer");
            compact_cache.counter.reset(raw_counter);
            D3D11_UNORDERED_ACCESS_VIEW_DESC counter_uav_desc{};
            counter_uav_desc.Format=DXGI_FORMAT_R32_TYPELESS;
            counter_uav_desc.ViewDimension=D3D11_UAV_DIMENSION_BUFFER;
            counter_uav_desc.Buffer.NumElements=1;
            counter_uav_desc.Buffer.Flags=D3D11_BUFFER_UAV_FLAG_RAW;
            ID3D11UnorderedAccessView* raw_counter_uav=nullptr;
            require(device->CreateUnorderedAccessView(compact_cache.counter.get(),&counter_uav_desc,
                                                       &raw_counter_uav),"Create compact counter UAV");
            compact_cache.counter_uav.reset(raw_counter_uav);
            D3D11_BUFFER_DESC counter_staging_desc{};
            counter_staging_desc.ByteWidth=4;
            counter_staging_desc.Usage=D3D11_USAGE_STAGING;
            counter_staging_desc.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
            ID3D11Buffer* raw_counter_staging=nullptr;
            require(device->CreateBuffer(&counter_staging_desc,nullptr,&raw_counter_staging),
                    "Create compact counter staging buffer");
            compact_cache.counter_staging.reset(raw_counter_staging);
            compact_cache.capacity_records=capacity;
        }
    }


public:
    explicit Compute(const string& path) {
        ID3D11Device* gpu=nullptr;
        ID3D11DeviceContext* immediate=nullptr;
        require(D3D11CreateDevice(nullptr,D3D_DRIVER_TYPE_HARDWARE,nullptr,0,nullptr,0,D3D11_SDK_VERSION,
                                  &gpu,nullptr,&immediate),"Create hardware device");
        device.reset(gpu);
        context.reset(immediate);
        D3D11_FEATURE_DATA_DOUBLES doubles{};
        require(device->CheckFeatureSupport(D3D11_FEATURE_DOUBLES,&doubles,sizeof(doubles)),"Check double support");
        if (!doubles.DoublePrecisionFloatShaderOps) throw runtime_error("The adapter lacks double shaders");

        IDXGIDevice* dxgi=nullptr;
        require(device->QueryInterface(__uuidof(IDXGIDevice),reinterpret_cast<void**>(&dxgi)),"Get DXGI device");
        Com<IDXGIDevice> owned(dxgi);
        IDXGIAdapter* adapter=nullptr;
        require(dxgi->GetAdapter(&adapter),"Get adapter");
        Com<IDXGIAdapter> owned_adapter(adapter);
        DXGI_ADAPTER_DESC desc{};
        require(adapter->GetDesc(&desc),"Get adapter name");
        wcerr<<L"GPU: "<<desc.Description<<endl;

        ifstream input_file(path,ios::binary);
        const string code{istreambuf_iterator<char>(input_file),{}};
        if (code.empty()) throw runtime_error("Missing shader source: "+path);
        ID3DBlob* bytes=nullptr;
        ID3DBlob* error=nullptr;
        const auto shader_path=fs::absolute(path).string();
        const auto result=D3DCompile(code.data(),code.size(),shader_path.c_str(),nullptr,
                                     D3D_COMPILE_STANDARD_FILE_INCLUDE,"main","cs_5_0",
                                     D3DCOMPILE_IEEE_STRICTNESS|D3DCOMPILE_OPTIMIZATION_LEVEL3,0,&bytes,&error);
        Com<ID3DBlob> compiled(bytes), diagnostics(error);
        if (error) cerr<<static_cast<const char*>(error->GetBufferPointer());
        require(result,"Compile compute shader");
        ID3D11ComputeShader* raw=nullptr;
        require(device->CreateComputeShader(bytes->GetBufferPointer(),bytes->GetBufferSize(),nullptr,&raw),"CreateComputeShader");
        shader.reset(raw);
    }

    template<class A>
    Com<ID3D11ShaderResourceView> upload_geometry(const vector<A>& data) const {
        return input(data,false);
    }

    template<class Output,class A,class B,class C>
    vector<Output> run(const vector<A>& first,const vector<B>& second,const vector<C>& third,
                       double& upload_submit,double& readback,double& kernel) const {
        const auto start=Clock::now();
        const auto geometry=upload_geometry(first);
        const double upload_ms=chrono::duration<double,milli>(Clock::now()-start).count();
        auto result=run_with_geometry<Output>(geometry.get(),second,third,upload_submit,readback,kernel);
        upload_submit+=upload_ms;
        return result;
    }

    template<class Output,class B,class C>
    vector<Output> run_with_geometry(ID3D11ShaderResourceView* geometry,const vector<B>& second,
                                     const vector<C>& third,double& upload_submit,double& readback,double& kernel,
                                     UINT lanes_per_job=1) const {
        const auto start=Clock::now();
        auto intervals=input(second,false), jobs=input(third,true);
        const vector<uint32_t> default_extra{0};
        auto extra=input(default_extra,false);
        const UINT bytes=static_cast<UINT>(third.size()*sizeof(Output));
        auto output=buffer(bytes,D3D11_USAGE_DEFAULT,D3D11_BIND_UNORDERED_ACCESS,0,D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS);
        auto staging=buffer(bytes,D3D11_USAGE_STAGING,0,D3D11_CPU_ACCESS_READ,0);
        D3D11_UNORDERED_ACCESS_VIEW_DESC desc{};
        desc.Format=DXGI_FORMAT_R32_TYPELESS;
        desc.ViewDimension=D3D11_UAV_DIMENSION_BUFFER;
        desc.Buffer.NumElements=bytes/4;
        desc.Buffer.Flags=D3D11_BUFFER_UAV_FLAG_RAW;
        ID3D11UnorderedAccessView* raw=nullptr;
        require(device->CreateUnorderedAccessView(output.get(),&desc,&raw),"CreateUnorderedAccessView");
        Com<ID3D11UnorderedAccessView> view(raw);
        auto query=[&](D3D11_QUERY type) {
            D3D11_QUERY_DESC q_desc{type,0};
            ID3D11Query* q=nullptr;
            require(device->CreateQuery(&q_desc,&q),"Create timestamp query");
            return Com<ID3D11Query>(q);
        };
        auto period=query(D3D11_QUERY_TIMESTAMP_DISJOINT);
        auto begin=query(D3D11_QUERY_TIMESTAMP), end=query(D3D11_QUERY_TIMESTAMP);
        ID3D11ShaderResourceView* inputs[]{geometry,intervals.get(),jobs.get(),extra.get()};
        context->CSSetShader(shader.get(),nullptr,0);
        context->CSSetShaderResources(0,4,inputs);
        context->CSSetUnorderedAccessViews(0,1,&raw,nullptr);
        context->Begin(period.get());
        context->End(begin.get());
        context->Dispatch(static_cast<UINT>((third.size()*lanes_per_job+63)/64),1,1);
        context->End(end.get());
        context->End(period.get());
        raw=nullptr;
        context->CSSetUnorderedAccessViews(0,1,&raw,nullptr);
        ID3D11ShaderResourceView* unbind[]{nullptr,nullptr,nullptr,nullptr};
        context->CSSetShaderResources(0,4,unbind);
        const auto submitted=Clock::now();
        vector<Output> result(third.size());
        context->CopyResource(staging.get(),output.get());
        D3D11_MAPPED_SUBRESOURCE map{};
        require(context->Map(staging.get(),0,D3D11_MAP_READ,0,&map),"Read GPU results");
        memcpy(result.data(),map.pData,bytes);
        context->Unmap(staging.get(),0);
        D3D11_QUERY_DATA_TIMESTAMP_DISJOINT timing{};
        uint64_t started=0, finished=0;
        if (context->GetData(period.get(),&timing,sizeof(timing),0)==S_OK && !timing.Disjoint && timing.Frequency &&
            context->GetData(begin.get(),&started,sizeof(started),0)==S_OK &&
            context->GetData(end.get(),&finished,sizeof(finished),0)==S_OK && finished>=started)
            kernel=(finished-started)*1000./timing.Frequency;
        upload_submit=chrono::duration<double,milli>(submitted-start).count();
        readback=chrono::duration<double,milli>(Clock::now()-submitted).count();
        return result;
    }

    template<class Output,class B,class C,class D>
    vector<Output> run_with_geometry_extra(ID3D11ShaderResourceView* geometry,
                                           const vector<B>& second,const vector<C>& third,
                                           const vector<D>& extra,double& upload_submit,
                                           double& readback,double& kernel,
                                           UINT lanes_per_job=1) const {
        const auto start=Clock::now();
        auto intervals=input(second,false), jobs=input(third,true);
        auto extra_view=input(extra,false);
        const UINT bytes=static_cast<UINT>(third.size()*sizeof(Output));
        ensure_batch_cache(bytes);
        ID3D11ShaderResourceView* inputs[]{geometry,intervals.get(),jobs.get(),extra_view.get()};
        context->CSSetShader(shader.get(),nullptr,0);
        context->CSSetShaderResources(0,4,inputs);
        ID3D11UnorderedAccessView* raw=batch_cache.uav.get();
        context->CSSetUnorderedAccessViews(0,1,&raw,nullptr);
        context->Begin(batch_cache.period.get());
        context->End(batch_cache.begin.get());
        context->Dispatch(static_cast<UINT>((third.size()*lanes_per_job+63)/64),1,1);
        context->End(batch_cache.end.get());
        context->End(batch_cache.period.get());
        raw=nullptr;
        context->CSSetUnorderedAccessViews(0,1,&raw,nullptr);
        ID3D11ShaderResourceView* unbind[]{nullptr,nullptr,nullptr,nullptr};
        context->CSSetShaderResources(0,4,unbind);
        const auto submitted=Clock::now();
        vector<Output> result(third.size());
        context->CopyResource(batch_cache.staging.get(),batch_cache.output.get());
        D3D11_MAPPED_SUBRESOURCE map{};
        require(context->Map(batch_cache.staging.get(),0,D3D11_MAP_READ,0,&map),"Read GPU results");
        memcpy(result.data(),map.pData,bytes);
        context->Unmap(batch_cache.staging.get(),0);
        D3D11_QUERY_DATA_TIMESTAMP_DISJOINT timing{};
        uint64_t started=0, finished=0;
        if (context->GetData(batch_cache.period.get(),&timing,sizeof(timing),0)==S_OK && !timing.Disjoint && timing.Frequency &&
            context->GetData(batch_cache.begin.get(),&started,sizeof(started),0)==S_OK &&
            context->GetData(batch_cache.end.get(),&finished,sizeof(finished),0)==S_OK && finished>=started)
            kernel=(finished-started)*1000./timing.Frequency;
        upload_submit=chrono::duration<double,milli>(submitted-start).count();
        readback=chrono::duration<double,milli>(Clock::now()-submitted).count();
        return result;
    }

    template<class B,class C,class D>
    vector<CompactRootRecord> run_compact_roots(ID3D11ShaderResourceView* geometry,
                                                const vector<B>& second,const vector<C>& third,
                                                const vector<D>& extra,double& upload_submit,
                                                double& readback,double& kernel,
                                                UINT lanes_per_job=32) const {
        static_assert(sizeof(CompactRootRecord)==16);
        const auto start=Clock::now();
        const UINT triples=static_cast<UINT>(third.size()*lanes_per_job);
        ensure_batch_cache(4u);
        ensure_compact_cache(triples*8u);
        const UINT counter_zero[4]={0,0,0,0};
        context->ClearUnorderedAccessViewUint(compact_cache.counter_uav.get(),counter_zero);
        auto extra_view=input(extra,false);
        ID3D11UnorderedAccessView* uavs[]{compact_cache.output_uav.get(),
                                          compact_cache.counter_uav.get()};
        context->CSSetShader(shader.get(),nullptr,0);
        context->CSSetUnorderedAccessViews(0,2,uavs,nullptr);

        const UINT job_count=static_cast<UINT>(third.size());
        // A single Dispatch may use at most 65,535 thread groups. With 32
        // lanes per job and 64 threads per group, more than 131,070 jobs must
        // be split into multiple dispatches while sharing one compact counter
        // and one final readback.
        const UINT max_dispatch_jobs=131070u;
        UINT dispatch_count=max(1u,(job_count+max_dispatch_jobs-1u)/max_dispatch_jobs);
        if (dispatch_count>1) {
            for (const auto& job : third)
                if (!(job[0]&0x80000000u)) { dispatch_count=1; break; }
        }
        const UINT dispatch_jobs=dispatch_count ?
            (job_count+dispatch_count-1u)/dispatch_count : 0u;

        vector<Com<ID3D11ShaderResourceView>> dispatch_indices,dispatch_job_views;
        if (dispatch_count==1) {
            dispatch_indices.push_back(input(second,false));
            dispatch_job_views.push_back(input(third,true));
            ID3D11ShaderResourceView* inputs[]{
                geometry,dispatch_indices.back().get(),dispatch_job_views.back().get(),
                extra_view.get()};
            context->CSSetShaderResources(0,4,inputs);
            context->Begin(batch_cache.period.get());
            context->End(batch_cache.begin.get());
            const UINT dispatch_threads=job_count*lanes_per_job;
            context->Dispatch((dispatch_threads+63u)/64u,1,1);
            context->End(batch_cache.end.get());
            context->End(batch_cache.period.get());
        } else {
            dispatch_indices.reserve(dispatch_count);
            dispatch_job_views.reserve(dispatch_count);
            auto full_index_storage=upload_storage(second,false);
            context->Begin(batch_cache.period.get());
            context->End(batch_cache.begin.get());
            for (UINT dispatch_index=0;dispatch_index<dispatch_count;++dispatch_index) {
                const UINT first_job=dispatch_index*dispatch_jobs;
                if (first_job>=job_count) break;
                const UINT count_jobs=min(dispatch_jobs,job_count-first_job);
                const UINT last_job=first_job+count_jobs-1;
                const uint32_t first_index=third[first_job][0]&0x7fffffffu;
                const uint32_t last_index=third[last_job][0]&0x7fffffffu;
                const uint32_t index_end=last_index+third[last_job][3]*3u;
                if (first_index>index_end || index_end>second.size())
                    throw runtime_error("Compact dispatch index slice is invalid");
                vector<C> sliced_jobs;
                sliced_jobs.reserve(count_jobs);
                for (UINT offset=0;offset<count_jobs;++offset) {
                    C job=third[first_job+offset];
                    job[0]=((job[0]&0x7fffffffu)-first_index)|0x80000000u;
                    sliced_jobs.push_back(job);
                }
                auto index_view=raw_subview(
                    full_index_storage.get(),first_index,index_end-first_index);
                if (!index_view) {
                    vector<B> sliced_indices(second.begin()+first_index,
                                             second.begin()+index_end);
                    index_view=input(sliced_indices,false);
                }
                dispatch_indices.push_back(move(index_view));
                dispatch_job_views.push_back(input(sliced_jobs,true));
                ID3D11ShaderResourceView* inputs[]{
                    geometry,dispatch_indices.back().get(),dispatch_job_views.back().get(),
                    extra_view.get()};
                context->CSSetShaderResources(0,4,inputs);
                const UINT dispatch_threads=count_jobs*lanes_per_job;
                context->Dispatch((dispatch_threads+63u)/64u,1,1);
            }
            context->End(batch_cache.end.get());
            context->End(batch_cache.period.get());
        }
        ID3D11UnorderedAccessView* no_uavs[]{nullptr,nullptr};
        context->CSSetUnorderedAccessViews(0,2,no_uavs,nullptr);
        ID3D11ShaderResourceView* unbind[]{nullptr,nullptr,nullptr,nullptr};
        context->CSSetShaderResources(0,4,unbind);
        const auto submitted=Clock::now();
        context->CopyResource(compact_cache.counter_staging.get(),compact_cache.counter.get());
        D3D11_MAPPED_SUBRESOURCE counter_map{};
        require(context->Map(compact_cache.counter_staging.get(),0,D3D11_MAP_READ,0,&counter_map),
                "Read compact root count");
        const UINT used=*static_cast<const UINT*>(counter_map.pData);
        context->Unmap(compact_cache.counter_staging.get(),0);
        if (used>compact_cache.capacity_records)
            throw runtime_error("Compact root output overflow");
        vector<CompactRootRecord> result(used);
        if (used>0) {
            D3D11_BOX box{0,0,0,static_cast<UINT>(used*sizeof(CompactRootRecord)),1,1};
            context->CopySubresourceRegion(compact_cache.staging.get(),0,0,0,0,
                                           compact_cache.output.get(),0,&box);
            D3D11_MAPPED_SUBRESOURCE map{};
            require(context->Map(compact_cache.staging.get(),0,D3D11_MAP_READ,0,&map),
                    "Read compact roots");
            memcpy(result.data(),map.pData,used*sizeof(CompactRootRecord));
            context->Unmap(compact_cache.staging.get(),0);
        }
        D3D11_QUERY_DATA_TIMESTAMP_DISJOINT timing{};
        uint64_t started=0, finished=0;
        if (context->GetData(batch_cache.period.get(),&timing,sizeof(timing),0)==S_OK &&
            !timing.Disjoint && timing.Frequency &&
            context->GetData(batch_cache.begin.get(),&started,sizeof(started),0)==S_OK &&
            context->GetData(batch_cache.end.get(),&finished,sizeof(finished),0)==S_OK &&
            finished>=started)
            kernel=(finished-started)*1000./timing.Frequency;
        upload_submit=chrono::duration<double,milli>(submitted-start).count();
        readback=chrono::duration<double,milli>(Clock::now()-submitted).count();
        return result;
    }
};

static vector<Window> finish(size_t index,const Batch& batch,const vector<StripResult>& gpu,size_t& fallback) {
    const auto& strips=batch.boundaries[index];
    vector<Window> covered;
    for (size_t i=0;i<strip_count;++i) {
        const auto& strip=gpu[index*strip_count+i];
        if (strip.count>max_ranges) {
            ++fallback;
            return cavity_filter::inner_rectangles(corpus[index].poly,corpus[index].bounds);
        }
        for (size_t j=0;j<strip.count;++j) {
            const auto [left,right]=strip.spans[j];
            auto adjacent=find_if(covered.begin(),covered.end(),[&](const auto& cell) {
                return cell.lo.x==left && cell.hi.x==right && cell.hi.y==strips[i];
            });
            if (adjacent!=covered.end()) adjacent->hi.y=strips[i+1];
            else covered.push_back({{left,strips[i]},{right,strips[i+1]}});
        }
    }
    auto area=[](Window cell) {return (cell.hi.x-cell.lo.x)*(cell.hi.y-cell.lo.y);};
    stable_sort(covered.begin(),covered.end(),[&](Window a,Window b) {return area(a)>area(b);});
    if (covered.size()>12) covered.resize(12);
    return covered;
}

static double elapsed(Clock::time_point start) {
    return chrono::duration<double,milli>(Clock::now()-start).count();
}

static double cpu(vector<vector<Window>>& results,unsigned workers) {
    results.resize(corpus.size());
    const auto start=Clock::now();
    auto work=[&](size_t k) {
        for (size_t i=k;i<corpus.size();i+=workers)
            results[i]=cavity_filter::inner_rectangles(corpus[i].poly,corpus[i].bounds);
    };
    if (workers==1) work(0);
    else {
        vector<jthread> threads;
        for (unsigned i=0;i<workers;++i) threads.emplace_back(work,i);
    }
    return elapsed(start);
}

static int benchmark_local(const Compute& gpu,double device_ms,const Model& model) {
    using cavity_filter::CoverRotation;
    static_assert(sizeof(Window)==32 && sizeof(CoverRotation)==72);
    const auto precompute_start=Clock::now();
    map<const Poly*,pair<uint32_t,uint32_t>> covers;
    vector<Window> local;
    for (size_t type=0;type<model.shapes.size();++type) for (const auto& form : model.shapes[type]) {
        const auto begin=static_cast<uint32_t>(local.size());
        const bool box=model.input.parts[type].versions[0].shape.kind==ShapeDef::Kind::Box;
        auto cover=cavity_filter::local_rectangles(form.poly,box);
        local.insert(local.end(),cover.begin(),cover.end());
        covers.emplace(&form.poly,pair{begin,static_cast<uint32_t>(local.size())});
    }
    const double precompute_ms=elapsed(precompute_start);

    vector<vector<Window>> original;
    const double old_sweep_ms=cpu(original,1);
    auto area=[](Window r) {return max(0.,r.hi.x-r.lo.x)*max(0.,r.hi.y-r.lo.y);};
    double old_area=0, new_area=0;
    for (size_t i=0;i<corpus.size();++i) {
        for (Window r : original[i]) old_area+=area(r);
        const auto [from,to]=covers.at(corpus[i].local);
        const CoverRotation transform(corpus[i].c,corpus[i].s);
        for (size_t j=from;j<to;++j) new_area+=area(transform.rectangle(local[j]));
    }

    Json::Array results;
    size_t mismatches=0, outside=0;
    double max_difference=0;
    for (int repeat=0;repeat<7;++repeat) {
        const auto cpu_start=Clock::now();
        vector<Window> reference;
        for (const auto& job : corpus) {
            const auto [from,to]=covers.at(job.local);
            const CoverRotation rotation(job.c,job.s);
            for (size_t i=from;i<to;++i) reference.push_back(rotation.rectangle(local[i]));
        }
        const double cpu_ms=elapsed(cpu_start);
        const auto gpu_start=Clock::now();
        vector<CoverRotation> rotations;
        vector<array<uint32_t,4>> jobs;
        for (const auto& job : corpus) {
            const auto pose=static_cast<uint32_t>(rotations.size());
            rotations.emplace_back(job.c,job.s);
            const auto [from,to]=covers.at(job.local);
            for (uint32_t i=from;i<to;++i) jobs.push_back({i,pose,0,0});
        }
        double upload=0,read=0,kernel=-1;
        const double prepare_ms=elapsed(gpu_start);
        const auto computed=gpu.run<Window>(local,rotations,jobs,upload,read,kernel);
        const double total_ms=elapsed(gpu_start);
        for (size_t i=0;i<jobs.size();++i) {
            const Window a=reference[i], b=computed[i];
            const double diff=max({abs(a.lo.x-b.lo.x),abs(a.lo.y-b.lo.y),abs(a.hi.x-b.hi.x),abs(a.hi.y-b.hi.y)});
            max_difference=max(max_difference,diff);
            if (diff>1e-9 || a.empty()!=b.empty()) ++mismatches;
            if (b.empty()) continue;
            const auto& rot=rotations[jobs[i][1]];
            const Window source=local[jobs[i][0]];
            for (double x : {b.lo.x,b.hi.x}) for (double y : {b.lo.y,b.hi.y}) {
                const Vec2 p{(rot.c*x+rot.s*y)/rot.norm_squared,(-rot.s*x+rot.c*y)/rot.norm_squared};
                if (!source.contains({p,p})) ++outside;
            }
        }
        results.emplace_back(Json::Object{{"rectangles",jobs.size()},{"cpu_total_ms",cpu_ms},
            {"gpu_total_ms",total_ms},{"gpu_kernel_ms",kernel},{"prepare_ms",prepare_ms},
            {"upload_submit_ms",upload},{"completion_read_ms",read}});
    }
    cout<<json_dump(Json::Object{{"jobs",corpus.size()},{"forms",covers.size()},
        {"local_precompute_ms",precompute_ms},{"device_and_shader_setup_ms",device_ms},
        {"reference_outline_sweep_ms_one_thread",old_sweep_ms},{"old_total_cover_area_mm2",old_area},
        {"new_total_cover_area_mm2",new_area},{"mismatches_over_1e_9_mm",mismatches},
        {"max_endpoint_difference_mm",max_difference},{"corners_outside_source",outside},
        {"runs",move(results)}},2)<<endl;
    return mismatches || outside ? 1 : 0;
}

#include "face-polynomial-benchmark.hpp"
#include "face-polynomial-overlap-benchmark.hpp"
#include "face-polynomial-pipeline-benchmark.hpp"
#include "face-nofit-equations-benchmark.hpp"
#include "face-nofit-roots-benchmark.hpp"
#include "face-nofit-layout-gate.hpp"

int main(int argc,char** argv) try {
    if (argc>1 && string_view(argv[1])=="--nofit-layout-gate") {
        if (argc<5 || argc>8)
            throw runtime_error("Usage: face-cavity-gpu --nofit-layout-gate <shader> <problem> <checkpoint> "
                                "[milliseconds; 0=unlimited] [debug] [case_limit]");
        const double milliseconds=argc>=6 ? stod(argv[5]) : 2000.;
        const bool debug=argc>=7 && string_view(argv[6])=="debug";
        if (argc>=7 && !debug) throw runtime_error("The optional gate mode must be 'debug'");
        const size_t case_limit=argc>=8 ? static_cast<size_t>(stoul(argv[7])) : 0;
        return nofit_bench::layout_gate(argv[2],argv[3],argv[4],milliseconds,debug,case_limit);
    }
    if (argc>1 && string_view(argv[1])=="--nofit-roots") {
        if (argc<5 || argc>6) throw runtime_error("Usage: face-cavity-gpu --nofit-roots <shader> <problem> <checkpoint> [threads]");
        return nofit_bench::run_roots(argv[2],argv[3],argv[4],argc==6 ? stoi(argv[5]) : 8);
    }
    if (argc>1 && string_view(argv[1])=="--nofit-equations") {
        if (argc<5 || argc>6) throw runtime_error("Usage: face-cavity-gpu --nofit-equations <shader> <problem> <checkpoint> [threads]");
        return nofit_bench::run(argv[2],argv[3],argv[4],argc==6 ? stoi(argv[5]) : 8);
    }
    if (argc>3 && string_view(argv[1])=="--polynomial-cpu-proof") {
        const auto input=parse_problem(parse_json_file(argv[2]),argv[2],false);
        const Model model(input,true);
        vector<Json> snapshots;
        for (int i=3;i<argc;++i) snapshots.push_back(parse_json_file(argv[i]));
        return polynomial_overlap_bench::check_cpu_proofs(model,snapshots);
    }
    if (argc>1 && string_view(argv[1])=="--polynomial-overlap-pipeline") {
        if (argc<6 || argc>11) throw runtime_error("Usage: face-cavity-gpu --polynomial-overlap-pipeline <seconds> <shader> <problem> <checkpoint> [tolerance_mm] [maximum_degree] [cpu_threads] [packet_size] [work_copies]");
        const double seconds=stod(argv[2]);
        if (!(seconds>0 && seconds<=120)) throw runtime_error("Invalid duration (seconds)");
        const double tolerance=argc>6 ? stod(argv[6]) : .1;
        const unsigned maximum_degree=argc>7 ? static_cast<unsigned>(stoul(argv[7])) : 5;
        const size_t cpu_threads=argc>8 ? static_cast<size_t>(stoul(argv[8])) : 8;
        const size_t packet_size=argc>9 ? static_cast<size_t>(stoul(argv[9])) : 0;
        const size_t work_copies=argc>10 ? static_cast<size_t>(stoul(argv[10])) : 1;
        if (!(tolerance>polynomial_overlap_bench::boundary_guard && isfinite(tolerance)))
            throw runtime_error("Invalid polynomial tolerance (mm)");
        if (maximum_degree<1 || maximum_degree>5)
            throw runtime_error("Invalid maximum polynomial degree");
        if (cpu_threads<1 || cpu_threads>256)
            throw runtime_error("Invalid CPU replay thread count");
        if (packet_size>1000000)
            throw runtime_error("Invalid packet size");
        if (work_copies<1 || work_copies>256)
            throw runtime_error("Invalid work copy count");
        const auto input=parse_problem(parse_json_file(argv[4]),argv[4],false);
        const Model model(input,true,true);
        if (!model.batch_by_part) throw runtime_error("Pipeline replay requires batch-by-part search");
        const Compute gpu(argv[3]);
        return polynomial_overlap_bench::run_pipeline(gpu,model,argv[5],seconds,tolerance,maximum_degree,
                                                      cpu_threads,packet_size,work_copies);
    }
    const bool scale_overlap=argc>1 && string_view(argv[1])=="--polynomial-overlap-scale";
    if (scale_overlap || (argc>1 && string_view(argv[1])=="--polynomial-overlap")) {
        if (argc<6) throw runtime_error("Usage: face-cavity-gpu --polynomial-overlap[-scale] <seconds> <shader> <problem> <search-result> ...");
        const double seconds=stod(argv[2]);
        if (!(seconds>0 && seconds<=120)) throw runtime_error("Invalid duration (seconds)");
        const auto input=parse_problem(parse_json_file(argv[4]),argv[4],false);
        const Model model(input,true);
        if (!model.batch_by_part) throw runtime_error("Replay requires the batch-by-part search");
        for (int i=5;i<argc;++i) polynomial_overlap_bench::collect(model,parse_json_file(argv[i]));
        const Compute gpu(argv[3]);
        return polynomial_overlap_bench::run(gpu,seconds,scale_overlap);
    }
    const bool polynomial=argc>1 && string_view(argv[1])=="--polynomial";
    double tolerance=0;
    unsigned ceiling=0;
    if (polynomial) {
        if (argc!=6) throw runtime_error("Usage: face-cavity-gpu --polynomial <mm> <degree> <shader> <problem>");
        tolerance=stod(argv[2]);
        ceiling=static_cast<unsigned>(stoul(argv[3]));
        argc-=3;
        argv+=3;
        const auto input=parse_problem(parse_json_file(argv[2]),argv[2],false);
        const Model model(input);
        const Compute gpu(argv[1]);
        return benchmark_polynomials(gpu,model,tolerance,ceiling);
    }
    const bool local=argc>1 && string_view(argv[1])=="--local-cover";
    if (local) {--argc; ++argv;}
    if (argc<4) throw runtime_error("Usage: face-cavity-gpu [--local-cover] <shader> <problem> <search-result> [<search-result> ...]");
    const auto input=parse_problem(parse_json_file(argv[2]),argv[2],false);
    const Model model(input);
    for (int i=3;i<argc;++i) collect(model,parse_json_file(argv[i]));
    if (corpus.size()<32) throw runtime_error("Insufficient real cover queries from the snapshots");
    const auto initialization=Clock::now();
    const Compute gpu(argv[1]);
    const double device_ms=elapsed(initialization);
    if (local) return benchmark_local(gpu,device_ms,model);
    Json::Array runs;
    size_t mismatches=0;
    for (unsigned repeat=0;repeat<5;++repeat) {
        vector<vector<Window>> reference, concurrent;
        const double cpu_one=cpu(reference,1), cpu_eight=cpu(concurrent,8);
        const auto start=Clock::now();
        const auto batch=prepare(corpus);
        const double prepare_ms=elapsed(start);
        double upload=0,read=0,kernel=-1;
        const auto raw=gpu.run<StripResult>(batch.edges,batch.intervals,batch.strips,upload,read,kernel);
        const auto assemble=Clock::now();
        vector<vector<Window>> result;
        size_t fallback=0;
        for (size_t i=0;i<corpus.size();++i) result.push_back(finish(i,batch,raw,fallback));
        const double finish_ms=elapsed(assemble), total=elapsed(start);
        auto same_window=[](Window x,Window y) {
            return x.lo.x==y.lo.x && x.lo.y==y.lo.y && x.hi.x==y.hi.x && x.hi.y==y.hi.y;
        };
        auto same=[&](const auto& a,const auto& b) {
            return equal(a.begin(),a.end(),b.begin(),b.end(),same_window);
        };
        size_t mismatch=0;
        for (size_t i=0;i<corpus.size();++i) {
            if (!same(reference[i],concurrent[i])) throw runtime_error("CPU reference diverged across thread counts");
            if (same(reference[i],result[i])) continue;
            ++mismatch;
            if (repeat==0 && mismatch<=4) {
                cerr<<"Cover "<<i<<" vertices="<<corpus[i].poly.outer.size()<<" holes="<<corpus[i].poly.holes.size()
                    <<" CPU="<<reference[i].size()<<" GPU="<<result[i].size()<<'\n'<<setprecision(17);
                const size_t cells_count=max(reference[i].size(),result[i].size());
                for (size_t j=0;j<cells_count;++j) {
                    if (j<min(reference[i].size(),result[i].size()) &&
                        same_window(reference[i][j],result[i][j])) continue;
                    for (const auto* cells : {&reference[i],&result[i]}) {
                        if (j>=cells->size()) { cerr<<" []"; continue; }
                        const auto [lo,hi]=(*cells)[j];
                        cerr<<" ["<<lo.x<<','<<lo.y<<','<<hi.x<<','<<hi.y<<']';
                    }
                    cerr<<'\n';
                }
            }
        }
        mismatches+=mismatch;
        runs.emplace_back(Json::Object{{"cpu_1_ms",cpu_one},{"cpu_8_ms",cpu_eight},{"gpu_total_ms",total},
                           {"prepare_ms",prepare_ms},{"upload_submit_ms",upload},{"completion_read_ms",read},{"gpu_kernel_ms",kernel},
                           {"finish_ms",finish_ms},{"cpu_fallbacks",fallback},{"mismatch",mismatch}});
    }
    cout<<json_dump(Json::Object{{"jobs",corpus.size()},{"device_and_shader_setup_ms",device_ms},
                                {"mismatches",mismatches},{"runs",move(runs)}},2)<<endl;
    return mismatches ? 1 : 0;
} catch (const exception& err) {
    cerr<<err.what()<<endl;
    return 2;
}
