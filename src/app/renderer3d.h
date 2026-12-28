// Direct3D 11 renderer for the piano, its action (keys, hammers, dampers),
// vibrating strings (from the FD simulation), the room and the microphones.
#pragma once
#include <d3d11.h>
#include <wrl/client.h>

#include <vector>

#include "../core/engine.h"
#include "../core/params.h"
#include "../core/piano_model.h"

struct Mat34 {
    float m[3][4];
    static Mat34 identity();
    static Mat34 translate(float x, float y, float z);
    static Mat34 scale(float x, float y, float z);
    static Mat34 rotX(float a);
    static Mat34 rotY(float a);
    static Mat34 rotZ(float a);
    Mat34 operator*(const Mat34& b) const;
    phy::Vec3 apply(const phy::Vec3& p) const;
};

struct Camera {
    float yaw = 0.9f, pitch = 0.55f, dist = 4.2f;
    phy::Vec3 target{6.0f, 0.85f, 5.0f};
    float fov = 0.75f;
};

std::vector<uint32_t> triangulatePoly(const std::vector<phy::Vec2>& poly);

struct SceneInput {
    const phy::Params* p = nullptr;
    const phy::VisualFrame* f = nullptr;
    float stringGain = 25.0f;     // visual exaggeration of the simulated string displacement
    float stringMaxMM = 5.0f;     // soft limit of the drawn displacement (0 = none)
    bool showRoom = true, showMics = true, showSources = false, showLid = true, cutaway = false;
    int highlightKey = -1;
};

class Renderer3D {
public:
    bool init(ID3D11Device* dev, ID3D11DeviceContext* ctx);
    void resize(int w, int h);
    void render(ID3D11RenderTargetView* rtv, int x, int y, int w, int h, const SceneInput& in);
    // returns key index under mouse (viewport coords) or -1
    int pickKey(float mx, float my, int vw, int vh, const phy::Params& p) const;
    Camera cam;
    void focusPiano(const phy::Params& p, int preset);

private:
    template <class T> using Com = Microsoft::WRL::ComPtr<T>;
    struct Vtx { float p[3]; float n[3]; };
    struct Inst { float r[3][4]; float c[4]; };
    struct LVtx { float p[3]; float c[4]; };
    struct Mesh {
        Com<ID3D11Buffer> vb, ib;
        UINT count = 0;
        std::vector<Inst> inst;
    };
    void buildMesh(Mesh& m, const std::vector<Vtx>& v, const std::vector<uint32_t>& idx);
    void buildPianoMeshes(const phy::HammerParams& hp);
    void add(Mesh& m, const Mat34& w, float r, float g, float b, float gloss = 0.1f);
    void line(const phy::Vec3& a, const phy::Vec3& b, float r, float g, float bl, float al = 1.0f);
    void computeViewProj(int w, int h, float out[4][4], phy::Vec3& eye) const;

    ID3D11Device* dev_ = nullptr;
    ID3D11DeviceContext* ctx_ = nullptr;
    Com<ID3D11VertexShader> vs_, lvs_;
    Com<ID3D11PixelShader> ps_, lps_;
    Com<ID3D11InputLayout> layout_, llayout_;
    Com<ID3D11Buffer> cb_, instBuf_, lineBuf_;
    Com<ID3D11Texture2D> depthTex_;
    Com<ID3D11DepthStencilView> dsv_;
    Com<ID3D11DepthStencilState> dss_;
    Com<ID3D11RasterizerState> rs_;
    Com<ID3D11BlendState> bs_;
    int w_ = 0, h_ = 0;
    Mesh cube_, cyl_, sphere_, rim_, board_, lid_;
    // grand casework (grand_case.cpp)
    Mesh bottom_, plate_, lidFlap_, leg_, ferrule_, lyrePost_, prop_, benchLeg_, pedal_, cheek_, fallboard_;
    Mesh bassBridge_, longBridge_;
    float bridgeStrike_ = -1.0f;
    int bridgeType_ = -1;
    std::vector<phy::Vec2> inner_;
    static constexpr float kLidTh = 0.022f;
    static constexpr float kFlapZ = 0.52f;   // the front flap of the lid folds back along this line
    void buildGrandMeshes();
    void drawGrandCase(const Mat34& PW, const phy::Params& P, const phy::VisualFrame* F, const SceneInput& in);
    void lathe(Mesh& m, const std::vector<phy::Vec2>& prof, int segs);
    void slab(Mesh& m, const std::vector<phy::Vec2>& poly, float y0, float y1);
    void sweep(Mesh& m, const std::vector<phy::Vec2>& path, const std::vector<phy::Vec2>& nrm,
               const std::vector<float>& miter, const std::vector<phy::Vec2>& prof);
    Mesh hamFelt_, hamUnder_, hamMold_;  // extruded hammer head profiles (y-z plane, unit thickness in x)
    void buildHammerMeshes();
    void extrudeProfile(Mesh& m, const std::vector<phy::Vec2>& prof);
    void drawHammer(const Mat34& frame, float t, float widthMM, float hot, float keyV);
    void drawUprightCase(const Mat34& PW, const phy::Params& P, const phy::VisualFrame* F, const SceneInput& in);
    static constexpr float kHeadH = 0.040f;  // hammer head height (shank axis -> crown)
    std::vector<LVtx> lines_;
    float builtStrike_ = -1;
    int builtType_ = -1;
    std::vector<phy::Vec2> outline_;
    static constexpr int kMaxInst = 8192;
    static constexpr int kMaxLineVerts = 262144;
};
