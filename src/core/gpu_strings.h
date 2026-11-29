// GPU backend: every string is one D3D11 compute thread group; the FD stencil,
// the hammer-felt contact and the dampers run entirely on the GPU, one dispatch per block.
#pragma once
#include <d3d11.h>
#include <string>
#include <vector>
#include <wrl/client.h>

#include "engine.h"

namespace phy {

class GpuStrings : public IStringBackend {
public:
    GpuStrings();
    ~GpuStrings() override;
    bool init(int fs, std::string& err);
    std::string adapterName() const { return adapter_; }
    const char* name() const override { return "GPU"; }
    void rebuild(std::vector<NoteVoice>& notes) override;
    void process(std::vector<NoteVoice*>& act, int B, const float* bridgeDisp, float coupling, float rampCoef) override;
    void resetNote(NoteVoice& n) override;

private:
    template <class T> using Com = Microsoft::WRL::ComPtr<T>;
    bool makeBuffer(UINT bytes, UINT stride, D3D11_USAGE usage, UINT bind, UINT cpu, Com<ID3D11Buffer>& b,
                    const void* init = nullptr);
    void flushResets();

    int fs_ = 48000;
    std::string adapter_;
    Com<ID3D11Device> dev_;
    Com<ID3D11DeviceContext> ctx_;
    Com<ID3D11ComputeShader> cs_;
    Com<ID3D11Buffer> cb_;
    Com<ID3D11Buffer> params_, state_, ham_, out_, outStage_, hamStage_;
    Com<ID3D11Buffer> items_, events_, bridge_;
    Com<ID3D11ShaderResourceView> paramsSrv_, itemsSrv_, eventsSrv_, bridgeSrv_;
    Com<ID3D11UnorderedAccessView> stateUav_, hamUav_, outUav_;
    int numStrings_ = 0;
    std::vector<int> stateOff_, stateLen_;
    std::vector<int> resets_;
    static constexpr int kMaxItems = kNumKeys * kMaxStrings;
    static constexpr int kMaxEvents = kMaxItems * 52;
};

}  // namespace phy
