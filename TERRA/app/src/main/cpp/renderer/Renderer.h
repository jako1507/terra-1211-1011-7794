#pragma once
#include <GLES3/gl32.h>
#include <vector>
#include "../math/TerraMath.h"
namespace terra {
struct Mesh { GLuint vao = 0, vbo = 0, ebo = 0; GLsizei count = 0; };
struct RenderItem { int mesh; Mat4 model; Vec3 albedo; float metallic, roughness; };
// PBR (Cook-Torrance) + PCF shadow map + HDR RGBA16F target + ACES tone mapping + gamma.
class Renderer {
public:
    bool init(int w, int h);
    void resize(int w, int h);
    void shutdown();
    void render(const std::vector<RenderItem>& items, const Mat4& view, const Mat4& proj, Vec3 camPos, Vec3 lightDir);
private:
    void makeHdr(int w, int h);
    void drawMesh(int m);
    Mesh meshes_[2];
    GLuint progDepth_ = 0, progPbr_ = 0, progPost_ = 0, emptyVao_ = 0;
    GLuint shadowFbo_ = 0, shadowTex_ = 0, hdrFbo_ = 0, hdrTex_ = 0, hdrDepth_ = 0;
    int w_ = 0, h_ = 0; static constexpr int kShadow = 2048;
};
}
