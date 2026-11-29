#include "gpu_strings.h"

#include <d3dcompiler.h>
#include <dxgi.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace phy {

namespace {

struct GPUParams {
    int N, os, hStart, hCount;
    float lam2, mu2, sigma0, s1c;
    float k, forceCoef, outCoef, pad0;
    float hamM, hamK, hamP, hamAlpha;
    float hW[16];
    int stateOff, pad1, pad2, pad3;
};
static_assert(sizeof(GPUParams) == 144, "layout");

struct GPUHam {
    float eta, etaPrev, prevXp, damp;
    float target, hard, lastF;
    int active;
    int steps, p0, p1, p2;
};
static_assert(sizeof(GPUHam) == 48, "layout");

struct GPUItem { uint32_t sid, evStart, evCount, row; };
struct GPUEvent { uint32_t off, type; float v, hard; };
struct GPUCB { uint32_t B, hasBridge; float ramp, pad; };

const char* kShader = R"HLSL(
#define MAXN 1024
#define TG 256
cbuffer CB : register(b0) { uint gB; uint gHasBridge; float gRamp; float gPad; };
struct SP {
    int N, os, hStart, hCount;
    float lam2, mu2, sigma0, s1c;
    float k, forceCoef, outCoef, pad0;
    float hamM, hamK, hamP, hamAlpha;
    float hW[16];
    int stateOff, pad1, pad2, pad3;
};
struct HS {
    float eta, etaPrev, prevXp, damp;
    float target, hard, lastF;
    int active;
    int steps, p0, p1, p2;
};
struct DI { uint sid, evStart, evCount, row; };
struct GE { uint off, type; float v, hard; };
StructuredBuffer<SP> P : register(t0);
StructuredBuffer<DI> items : register(t1);
StructuredBuffer<GE> evs : register(t2);
StructuredBuffer<float> bridge : register(t3);
RWStructuredBuffer<float> U : register(u0);
RWStructuredBuffer<HS> H : register(u1);
RWStructuredBuffer<float> O : register(u2);

groupshared float g[3][MAXN + 4];
groupshared float gF;

[numthreads(TG, 1, 1)]
void main(uint3 gid : SV_GroupID, uint3 tid3 : SV_GroupThreadID) {
    uint tid = tid3.x;
    DI it = items[gid.x];
    SP p = P[it.sid];
    HS h = H[it.sid];
    int N = p.N;
    // load state: prev in buffer 0, cur in buffer 1 (index offset +2)
    for (int l = (int)tid; l <= N; l += TG) {
        g[0][l + 2] = U[p.stateOff + l];
        g[1][l + 2] = U[p.stateOff + N + 1 + l];
    }
    int prv = 0, cur = 1, nxt = 2;
    float damp = h.damp, target = h.target;
    float coefFor = -1.0;
    float cC = 0, cA = 0, cB = 0, cP = 0, cQ = 0, fC = 0;
    uint ei = 0;
    float invOs = 1.0 / p.os;
    GroupMemoryBarrierWithGroupSync();
    [loop] for (uint s = 0; s < gB; ++s) {
        // events (uniform across the group)
        [loop] while (ei < it.evCount && evs[it.evStart + ei].off <= s) {
            GE e = evs[it.evStart + ei];
            if (e.type == 0) {
                float uh = 0;
                for (int i = 0; i < p.hCount; ++i) uh += p.hW[i] * g[cur][p.hStart + i + 2];
                h.eta = uh; h.etaPrev = uh - e.v * p.k; h.prevXp = 0; h.steps = 0; h.active = 1; h.hard = e.hard;
            } else {
                target = e.v;
            }
            ++ei;
        }
        float b = gHasBridge ? bridge[it.row * gB + s] : 0.0;
        if (damp != target) {
            float d = target - damp;
            damp += d * gRamp;
            if (abs(d) < 1e-3) damp = target;
        }
        if (damp != coefFor) {
            float s0k = (p.sigma0 + damp) * p.k;
            float inv = 1.0 / (1.0 + s0k);
            cC = (2.0 - 2.0 * p.lam2 - 6.0 * p.mu2 - 2.0 * p.s1c) * inv;
            cA = (p.lam2 + 4.0 * p.mu2 + p.s1c) * inv;
            cB = (-p.mu2) * inv;
            cP = (-(1.0 - s0k) + 2.0 * p.s1c) * inv;
            cQ = (-p.s1c) * inv;
            fC = p.forceCoef * inv;
            coefFor = damp;
        }
        float acc = 0;
        [loop] for (int o = 0; o < p.os; ++o) {
            float xi = 0;
            if (tid == 0) {
                g[cur][1] = -g[cur][3];
                g[cur][N + 3] = 2.0 * g[cur][N + 2] - g[cur][N + 1];
                float F = 0;
                if (h.active) {
                    float uh = 0;
                    for (int i = 0; i < p.hCount; ++i) uh += p.hW[i] * g[cur][p.hStart + i + 2];
                    xi = h.eta - uh;
                    if (xi > 0) {
                        float xp = pow(xi, p.hamP);
                        F = p.hamK * h.hard * (xp + p.hamAlpha * (xp - h.prevXp) / p.k);
                        F = max(F, 0.0);
                        h.prevXp = xp;
                    } else {
                        h.prevXp = 0;
                    }
                    h.lastF = F;
                }
                gF = F;
            }
            GroupMemoryBarrierWithGroupSync();
            float F = gF;
            for (int l = (int)tid + 1; l < N; l += TG) {
                int j = l + 2;
                float v = cC * g[cur][j] + cA * (g[cur][j + 1] + g[cur][j - 1]) + cB * (g[cur][j + 2] + g[cur][j - 2]) +
                          cP * g[prv][j] + cQ * (g[prv][j + 1] + g[prv][j - 1]);
                int hi = l - p.hStart;
                if (F > 0 && hi >= 0 && hi < p.hCount) v += fC * F * p.hW[hi];
                g[nxt][j] = v;
            }
            if (tid == 0) {
                g[nxt][2] = 0;
                g[nxt][N + 2] = b;
            }
            GroupMemoryBarrierWithGroupSync();
            if (tid == 0) {
                acc += p.outCoef * (g[nxt][N + 1] - b);
                if (h.active) {
                    float etaN = 2.0 * h.eta - h.etaPrev - p.k * p.k * F / p.hamM;
                    h.etaPrev = h.eta;
                    h.eta = etaN;
                    h.steps += 1;
                    float vel = h.eta - h.etaPrev;
                    if ((xi < -1e-3 && vel < 0 && h.steps > 20) || h.steps > (int)(0.2 / p.k)) {
                        h.active = 0;
                        h.lastF = 0;
                    }
                }
            }
            int t = prv; prv = cur; cur = nxt; nxt = t;
        }
        if (tid == 0) O[it.row * gB + s] = acc * invOs;
    }
    GroupMemoryBarrierWithGroupSync();
    for (int l2 = (int)tid; l2 <= N; l2 += TG) {
        U[p.stateOff + l2] = g[prv][l2 + 2];
        U[p.stateOff + N + 1 + l2] = g[cur][l2 + 2];
    }
    if (tid == 0) {
        h.damp = damp;
        h.target = target;
        H[it.sid] = h;
    }
}
)HLSL";

}  // namespace

GpuStrings::GpuStrings() = default;
GpuStrings::~GpuStrings() = default;

bool GpuStrings::makeBuffer(UINT bytes, UINT stride, D3D11_USAGE usage, UINT bind, UINT cpu, Com<ID3D11Buffer>& b,
                            const void* init) {
    D3D11_BUFFER_DESC d{};
    d.ByteWidth = std::max<UINT>(bytes, 16);
    d.Usage = usage;
    d.BindFlags = bind;
    d.CPUAccessFlags = cpu;
    if (stride) {
        d.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
        d.StructureByteStride = stride;
    }
    D3D11_SUBRESOURCE_DATA sd{init, 0, 0};
    return SUCCEEDED(dev_->CreateBuffer(&d, init ? &sd : nullptr, b.ReleaseAndGetAddressOf()));
}

bool GpuStrings::init(int fs, std::string& err) {
    fs_ = fs;
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_11_0;
    // pick the adapter with the most dedicated memory (the discrete GPU)
    Com<IDXGIFactory1> fac;
    Com<IDXGIAdapter1> best;
    SIZE_T bestMem = 0;
    if (SUCCEEDED(CreateDXGIFactory1(__uuidof(IDXGIFactory1), (void**)fac.GetAddressOf()))) {
        Com<IDXGIAdapter1> a;
        for (UINT i = 0; fac->EnumAdapters1(i, a.ReleaseAndGetAddressOf()) != DXGI_ERROR_NOT_FOUND; ++i) {
            DXGI_ADAPTER_DESC1 d;
            a->GetDesc1(&d);
            if (d.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) continue;
            if (d.DedicatedVideoMemory > bestMem) { bestMem = d.DedicatedVideoMemory; best = a; }
        }
    }
    HRESULT hr = D3D11CreateDevice(best.Get(), best ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, &fl, 1,
                                   D3D11_SDK_VERSION, dev_.GetAddressOf(), nullptr, ctx_.GetAddressOf());
    if (FAILED(hr)) { err = "D3D11CreateDevice failed"; return false; }
    if (best) {
        DXGI_ADAPTER_DESC1 d;
        best->GetDesc1(&d);
        char name[256];
        WideCharToMultiByte(CP_UTF8, 0, d.Description, -1, name, sizeof(name), nullptr, nullptr);
        adapter_ = name;
    } else {
        adapter_ = "GPU";
    }
    Com<ID3DBlob> blob, errs;
    hr = D3DCompile(kShader, strlen(kShader), "strings.hlsl", nullptr, nullptr, "main", "cs_5_0",
                    D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, blob.GetAddressOf(), errs.GetAddressOf());
    if (FAILED(hr)) {
        err = errs ? std::string((const char*)errs->GetBufferPointer(), errs->GetBufferSize()) : "compile failed";
        return false;
    }
    if (FAILED(dev_->CreateComputeShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, cs_.GetAddressOf()))) {
        err = "CreateComputeShader failed";
        return false;
    }
    makeBuffer(sizeof(GPUCB), 0, D3D11_USAGE_DYNAMIC, D3D11_BIND_CONSTANT_BUFFER, D3D11_CPU_ACCESS_WRITE, cb_);
    makeBuffer(sizeof(GPUItem) * kMaxItems, sizeof(GPUItem), D3D11_USAGE_DYNAMIC, D3D11_BIND_SHADER_RESOURCE,
               D3D11_CPU_ACCESS_WRITE, items_);
    makeBuffer(sizeof(GPUEvent) * kMaxEvents, sizeof(GPUEvent), D3D11_USAGE_DYNAMIC, D3D11_BIND_SHADER_RESOURCE,
               D3D11_CPU_ACCESS_WRITE, events_);
    makeBuffer(sizeof(float) * kMaxItems * kMaxBlock, sizeof(float), D3D11_USAGE_DYNAMIC, D3D11_BIND_SHADER_RESOURCE,
               D3D11_CPU_ACCESS_WRITE, bridge_);
    makeBuffer(sizeof(float) * kMaxItems * kMaxBlock, sizeof(float), D3D11_USAGE_DEFAULT, D3D11_BIND_UNORDERED_ACCESS, 0,
               out_);
    makeBuffer(sizeof(float) * kMaxItems * kMaxBlock, 0, D3D11_USAGE_STAGING, 0, D3D11_CPU_ACCESS_READ, outStage_);
    dev_->CreateShaderResourceView(items_.Get(), nullptr, itemsSrv_.GetAddressOf());
    dev_->CreateShaderResourceView(events_.Get(), nullptr, eventsSrv_.GetAddressOf());
    dev_->CreateShaderResourceView(bridge_.Get(), nullptr, bridgeSrv_.GetAddressOf());
    dev_->CreateUnorderedAccessView(out_.Get(), nullptr, outUav_.GetAddressOf());
    return true;
}

void GpuStrings::rebuild(std::vector<NoteVoice>& notes) {
    if (!dev_) return;
    std::vector<GPUParams> ps;
    stateOff_.clear();
    stateLen_.clear();
    int off = 0;
    for (auto& n : notes) {
        for (int i = 0; i < kMaxStrings; ++i) n.gpuSlot[i] = -1;
        for (int i = 0; i < n.nStr; ++i) {
            const FDCoeffs& c = n.coeffs[i];
            GPUParams g{};
            g.N = std::min(c.N, kGpuMaxPoints);
            g.os = c.os;
            g.hStart = c.hStart;
            g.hCount = c.hCount;
            g.lam2 = c.lam2; g.mu2 = c.mu2; g.sigma0 = c.sigma0; g.s1c = c.s1c;
            g.k = c.k; g.forceCoef = c.forceCoef; g.outCoef = c.outCoef;
            g.hamM = c.hamM; g.hamK = c.hamK; g.hamP = c.hamP; g.hamAlpha = c.hamAlpha;
            for (int w = 0; w < 16; ++w) g.hW[w] = c.hW[w];
            g.stateOff = off;
            n.gpuSlot[i] = (int)ps.size();
            stateOff_.push_back(off);
            stateLen_.push_back(2 * (g.N + 1));
            off += 2 * (g.N + 1);
            ps.push_back(g);
        }
    }
    numStrings_ = (int)ps.size();
    makeBuffer(sizeof(GPUParams) * std::max(1, numStrings_), sizeof(GPUParams), D3D11_USAGE_IMMUTABLE,
               D3D11_BIND_SHADER_RESOURCE, 0, params_, ps.data());
    std::vector<float> zeros(std::max(1, off), 0.0f);
    makeBuffer(sizeof(float) * std::max(1, off), sizeof(float), D3D11_USAGE_DEFAULT, D3D11_BIND_UNORDERED_ACCESS, 0,
               state_, zeros.data());
    std::vector<GPUHam> hz(std::max(1, numStrings_));
    std::memset(hz.data(), 0, sizeof(GPUHam) * hz.size());
    makeBuffer(sizeof(GPUHam) * (UINT)hz.size(), sizeof(GPUHam), D3D11_USAGE_DEFAULT, D3D11_BIND_UNORDERED_ACCESS, 0, ham_,
               hz.data());
    makeBuffer(sizeof(GPUHam) * (UINT)hz.size(), 0, D3D11_USAGE_STAGING, 0, D3D11_CPU_ACCESS_READ, hamStage_);
    dev_->CreateShaderResourceView(params_.Get(), nullptr, paramsSrv_.ReleaseAndGetAddressOf());
    dev_->CreateUnorderedAccessView(state_.Get(), nullptr, stateUav_.ReleaseAndGetAddressOf());
    dev_->CreateUnorderedAccessView(ham_.Get(), nullptr, hamUav_.ReleaseAndGetAddressOf());
    resets_.clear();
}

void GpuStrings::resetNote(NoteVoice& n) {
    for (int i = 0; i < n.nStr; ++i)
        if (n.gpuSlot[i] >= 0) resets_.push_back(n.gpuSlot[i]);
}

void GpuStrings::flushResets() {
    if (resets_.empty()) return;
    std::vector<float> zeros;
    GPUHam hz{};
    for (int sid : resets_) {
        if (sid >= numStrings_) continue;
        zeros.assign(stateLen_[sid], 0.0f);
        D3D11_BOX box{(UINT)(stateOff_[sid] * 4), 0, 0, (UINT)((stateOff_[sid] + stateLen_[sid]) * 4), 1, 1};
        ctx_->UpdateSubresource(state_.Get(), 0, &box, zeros.data(), 0, 0);
        D3D11_BOX hb{(UINT)(sid * sizeof(GPUHam)), 0, 0, (UINT)((sid + 1) * sizeof(GPUHam)), 1, 1};
        ctx_->UpdateSubresource(ham_.Get(), 0, &hb, &hz, 0, 0);
    }
    resets_.clear();
}

void GpuStrings::process(std::vector<NoteVoice*>& act, int B, const float* bridgeDisp, float coupling, float rampCoef) {
    for (auto* n : act) std::memset(n->out, 0, sizeof(float) * B);
    if (!dev_ || act.empty()) return;
    flushResets();
    std::vector<GPUItem> items;
    std::vector<GPUEvent> evs;
    struct Map { NoteVoice* n; int s; };
    std::vector<Map> map;
    for (auto* n : act) {
        float sigmaD = 6.9078f / std::max(0.02f, n->kp.damperT60);
        for (int i = 0; i < n->nStr; ++i) {
            int sid = n->gpuSlot[i];
            if (sid < 0) continue;
            GPUItem it{(uint32_t)sid, (uint32_t)evs.size(), 0, (uint32_t)items.size()};
            evs.push_back({0, 1, n->curDamp * sigmaD, 1});
            for (int e = 0; e < n->nev; ++e) {
                const NoteEvent& ne = n->ev[e];
                if (ne.type == 0) {
                    if (!n->struck[i]) continue;
                    evs.push_back({(uint32_t)ne.off, 0, ne.v, ne.soft ? 0.75f : 1.0f});
                } else {
                    evs.push_back({(uint32_t)ne.off, 1, ne.v * sigmaD, 1});
                }
            }
            it.evCount = (uint32_t)evs.size() - it.evStart;
            items.push_back(it);
            map.push_back({n, i});
        }
    }
    if (items.empty()) return;
    auto upload = [&](ID3D11Buffer* b, const void* data, size_t bytes) {
        D3D11_MAPPED_SUBRESOURCE m;
        if (SUCCEEDED(ctx_->Map(b, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            std::memcpy(m.pData, data, bytes);
            ctx_->Unmap(b, 0);
        }
    };
    upload(items_.Get(), items.data(), sizeof(GPUItem) * items.size());
    upload(events_.Get(), evs.data(), sizeof(GPUEvent) * std::min<size_t>(evs.size(), kMaxEvents));
    // bridge motion (sympathetic coupling): one row per string
    const bool hasBridge = coupling > 0 && bridgeDisp;
    if (hasBridge) {
        std::vector<float> rows(items.size() * B);
        for (size_t r = 0; r < map.size(); ++r) {
            const NoteVoice* n = map[r].n;
            const float* d0 = bridgeDisp + (size_t)n->seg0 * B;
            const float* d1 = bridgeDisp + (size_t)(n->seg0 + 1) * B;
            const float c = n->source ? 0.0f : coupling;
            for (int t = 0; t < B; ++t) rows[r * B + t] = c * (d0[t] * (1 - n->segW) + d1[t] * n->segW);
        }
        upload(bridge_.Get(), rows.data(), sizeof(float) * rows.size());
    }
    GPUCB cb{(uint32_t)B, hasBridge ? 1u : 0u, rampCoef, 0};
    upload(cb_.Get(), &cb, sizeof(cb));
    ID3D11ShaderResourceView* srvs[4] = {paramsSrv_.Get(), itemsSrv_.Get(), eventsSrv_.Get(), bridgeSrv_.Get()};
    ID3D11UnorderedAccessView* uavs[3] = {stateUav_.Get(), hamUav_.Get(), outUav_.Get()};
    ctx_->CSSetShader(cs_.Get(), nullptr, 0);
    ctx_->CSSetConstantBuffers(0, 1, cb_.GetAddressOf());
    ctx_->CSSetShaderResources(0, 4, srvs);
    ctx_->CSSetUnorderedAccessViews(0, 3, uavs, nullptr);
    ctx_->Dispatch((UINT)items.size(), 1, 1);
    ID3D11UnorderedAccessView* nullU[3] = {};
    ctx_->CSSetUnorderedAccessViews(0, 3, nullU, nullptr);
    D3D11_BOX box{0, 0, 0, (UINT)(items.size() * B * sizeof(float)), 1, 1};
    ctx_->CopySubresourceRegion(outStage_.Get(), 0, 0, 0, 0, out_.Get(), 0, &box);
    ctx_->CopyResource(hamStage_.Get(), ham_.Get());
    D3D11_MAPPED_SUBRESOURCE m;
    if (SUCCEEDED(ctx_->Map(outStage_.Get(), 0, D3D11_MAP_READ, 0, &m))) {
        const float* o = (const float*)m.pData;
        for (size_t r = 0; r < map.size(); ++r) {
            float* dst = map[r].n->out;
            const float* src = o + r * B;
            for (int t = 0; t < B; ++t) dst[t] += src[t];
        }
        ctx_->Unmap(outStage_.Get(), 0);
    }
    if (SUCCEEDED(ctx_->Map(hamStage_.Get(), 0, D3D11_MAP_READ, 0, &m))) {
        const GPUHam* h = (const GPUHam*)m.pData;
        for (auto& mp : map) {
            int sid = mp.n->gpuSlot[mp.s];
            mp.n->gHam[mp.s] = h[sid].active != 0;
            mp.n->gEta[mp.s] = h[sid].eta;
            mp.n->gVel[mp.s] = (h[sid].eta - h[sid].etaPrev) / std::max(1e-9f, mp.n->coeffs[mp.s].k);
        }
        ctx_->Unmap(hamStage_.Get(), 0);
    }
}

}  // namespace phy
