#include "Renderer.h"
#include "../core/Logger.h"
namespace terra {
static const char* kDepthVS = R"GLSL(#version 320 es
layout(location=0) in vec3 aPos;
uniform mat4 uLightVP; uniform mat4 uModel;
void main(){ gl_Position = uLightVP * uModel * vec4(aPos,1.0); }
)GLSL";
static const char* kDepthFS = R"GLSL(#version 320 es
precision highp float;
void main(){}
)GLSL";
static const char* kPbrVS = R"GLSL(#version 320 es
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNrm;
uniform mat4 uModel, uVP, uLightVP;
out vec3 vW; out vec3 vN; out vec4 vL;
void main(){
  vec4 w = uModel * vec4(aPos,1.0);
  vW = w.xyz; vN = mat3(uModel) * aNrm; vL = uLightVP * w;
  gl_Position = uVP * w;
}
)GLSL";
static const char* kPbrFS = R"GLSL(#version 320 es
precision highp float;
precision highp sampler2DShadow;
in vec3 vW; in vec3 vN; in vec4 vL;
uniform vec3 uCam, uLightDir, uAlbedo, uLightColor;
uniform float uMetal, uRough;
uniform sampler2DShadow uShadow;
out vec4 o;
const float PI = 3.14159265;
float D(float nh, float a){ float a2=a*a; float d=nh*nh*(a2-1.0)+1.0; return a2/(PI*d*d); }
float G1(float x, float k){ return x/(x*(1.0-k)+k); }
float shadowTerm(float nl){
  vec3 p = vL.xyz/vL.w*0.5+0.5;
  if(p.z>1.0||p.x<0.0||p.x>1.0||p.y<0.0||p.y>1.0) return 1.0;
  float bias = max(0.003*(1.0-nl), 0.0008);
  vec2 ts = 1.0/vec2(textureSize(uShadow,0));
  float s = 0.0;
  for(int x=-1;x<=1;x++) for(int y=-1;y<=1;y++)
    s += texture(uShadow, vec3(p.xy+vec2(float(x),float(y))*ts, p.z-bias));
  return s/9.0;
}
void main(){
  vec3 N=normalize(vN), V=normalize(uCam-vW), L=normalize(-uLightDir), H=normalize(V+L);
  float nl=max(dot(N,L),0.0), nv=max(dot(N,V),1e-4), nh=max(dot(N,H),0.0), vh=max(dot(V,H),0.0);
  float a=uRough*uRough, k=(uRough+1.0)*(uRough+1.0)/8.0;
  vec3 f0=mix(vec3(0.04),uAlbedo,uMetal);
  vec3 F=f0+(1.0-f0)*pow(1.0-vh,5.0);
  vec3 spec=D(nh,max(a,0.002))*G1(nl,k)*G1(nv,k)*F/(4.0*nv*max(nl,1e-4));
  vec3 kd=(1.0-F)*(1.0-uMetal);
  vec3 Lo=(kd*uAlbedo/PI+spec)*uLightColor*nl*shadowTerm(nl);
  vec3 sky=mix(vec3(0.03,0.03,0.04),vec3(0.25,0.35,0.55),N.y*0.5+0.5);
  vec3 amb=sky*uAlbedo*(1.0-uMetal*0.8);
  o=vec4(Lo+amb,1.0);
}
)GLSL";
static const char* kPostVS = R"GLSL(#version 320 es
out vec2 uv;
void main(){
  vec2 p = vec2(float((gl_VertexID<<1)&2), float(gl_VertexID&2));
  uv = p; gl_Position = vec4(p*2.0-1.0, 0.0, 1.0);
}
)GLSL";
static const char* kPostFS = R"GLSL(#version 320 es
precision highp float;
in vec2 uv; uniform sampler2D uHdr; out vec4 o;
void main(){
  vec3 c = texture(uHdr, uv).rgb;
  c = (c*(2.51*c+0.03))/(c*(2.43*c+0.59)+0.14); // ACES filmic (Narkowicz)
  c = pow(clamp(c,0.0,1.0), vec3(1.0/2.2));        // gamma
  o = vec4(c,1.0);
}
)GLSL";

static GLuint compile(GLenum type, const char* src) {
    GLuint s = glCreateShader(type); glShaderSource(s, 1, &src, nullptr); glCompileShader(s);
    GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char b[1024]; glGetShaderInfoLog(s, 1024, nullptr, b); LOGE("shader error: %s", b); }
    return s;
}
static GLuint makeProgram(const char* vs, const char* fs) {
    GLuint v = compile(GL_VERTEX_SHADER, vs), f = compile(GL_FRAGMENT_SHADER, fs), p = glCreateProgram();
    glAttachShader(p, v); glAttachShader(p, f); glLinkProgram(p);
    GLint ok = 0; glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) { char b[1024]; glGetProgramInfoLog(p, 1024, nullptr, b); LOGE("link error: %s", b); }
    glDeleteShader(v); glDeleteShader(f); return p;
}
static Mesh upload(const std::vector<float>& v, const std::vector<uint16_t>& idx) {
    Mesh m; m.count = (GLsizei)idx.size();
    glGenVertexArrays(1, &m.vao); glBindVertexArray(m.vao);
    glGenBuffers(1, &m.vbo); glBindBuffer(GL_ARRAY_BUFFER, m.vbo);
    glBufferData(GL_ARRAY_BUFFER, v.size() * sizeof(float), v.data(), GL_STATIC_DRAW);
    glGenBuffers(1, &m.ebo); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size() * sizeof(uint16_t), idx.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 24, (void*)0);
    glEnableVertexAttribArray(1); glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 24, (void*)12);
    glBindVertexArray(0); return m;
}
static Mesh makeSphere() { // radius 1
    const int R = 20, S = 32; std::vector<float> v; std::vector<uint16_t> idx;
    for (int i = 0; i <= R; ++i) for (int j = 0; j <= S; ++j) {
        float th = 3.14159265f * i / R, ph = 6.2831853f * j / S;
        float x = std::sin(th) * std::cos(ph), y = std::cos(th), z = std::sin(th) * std::sin(ph);
        v.insert(v.end(), {x, y, z, x, y, z});
    }
    for (int i = 0; i < R; ++i) for (int j = 0; j < S; ++j) {
        uint16_t a = i * (S + 1) + j, b = a + S + 1;
        idx.insert(idx.end(), {a, b, (uint16_t)(a + 1), (uint16_t)(a + 1), b, (uint16_t)(b + 1)});
    }
    return upload(v, idx);
}
static Mesh makeCube() { // edge 1
    const float F[6][9] = {{1,0,0, 0,0,-1, 0,1,0}, {-1,0,0, 0,0,1, 0,1,0}, {0,1,0, 1,0,0, 0,0,-1},
                           {0,-1,0, 1,0,0, 0,0,1}, {0,0,1, 1,0,0, 0,1,0}, {0,0,-1, -1,0,0, 0,1,0}};
    const float sx[4] = {-1, 1, 1, -1}, sy[4] = {-1, -1, 1, 1};
    std::vector<float> v; std::vector<uint16_t> idx;
    for (int f = 0; f < 6; ++f) {
        uint16_t base = (uint16_t)(v.size() / 6);
        for (int k = 0; k < 4; ++k) {
            for (int c = 0; c < 3; ++c) v.push_back(.5f * F[f][c] + .5f * sx[k] * F[f][3 + c] + .5f * sy[k] * F[f][6 + c]);
            for (int c = 0; c < 3; ++c) v.push_back(F[f][c]);
        }
        idx.insert(idx.end(), {base, (uint16_t)(base + 1), (uint16_t)(base + 2), base, (uint16_t)(base + 2), (uint16_t)(base + 3)});
    }
    return upload(v, idx);
}
void Renderer::makeHdr(int w, int h) {
    w_ = w; h_ = h;
    if (!hdrTex_) glGenTextures(1, &hdrTex_);
    glBindTexture(GL_TEXTURE_2D, hdrTex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, w, h, 0, GL_RGBA, GL_HALF_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    if (!hdrDepth_) glGenRenderbuffers(1, &hdrDepth_);
    glBindRenderbuffer(GL_RENDERBUFFER, hdrDepth_); glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    if (!hdrFbo_) glGenFramebuffers(1, &hdrFbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, hdrFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, hdrTex_, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, hdrDepth_);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) LOGE("HDR FBO incomplete");
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}
bool Renderer::init(int w, int h) {
    LOGI("GL: %s | %s", glGetString(GL_RENDERER), glGetString(GL_VERSION));
    progDepth_ = makeProgram(kDepthVS, kDepthFS); progPbr_ = makeProgram(kPbrVS, kPbrFS); progPost_ = makeProgram(kPostVS, kPostFS);
    meshes_[0] = makeSphere(); meshes_[1] = makeCube();
    glGenVertexArrays(1, &emptyVao_);
    glGenTextures(1, &shadowTex_); glBindTexture(GL_TEXTURE_2D, shadowTex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kShadow, kShadow, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glGenFramebuffers(1, &shadowFbo_); glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTex_, 0);
    GLenum none = GL_NONE; glDrawBuffers(1, &none); glReadBuffer(GL_NONE);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) LOGE("shadow FBO incomplete");
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    makeHdr(w, h);
    return true;
}
void Renderer::resize(int w, int h) { if (w != w_ || h != h_) makeHdr(w, h); }
void Renderer::shutdown() {
    for (auto& m : meshes_) { glDeleteVertexArrays(1, &m.vao); glDeleteBuffers(1, &m.vbo); glDeleteBuffers(1, &m.ebo); m = Mesh(); }
    glDeleteProgram(progDepth_); glDeleteProgram(progPbr_); glDeleteProgram(progPost_);
    glDeleteFramebuffers(1, &shadowFbo_); glDeleteFramebuffers(1, &hdrFbo_);
    glDeleteTextures(1, &shadowTex_); glDeleteTextures(1, &hdrTex_); glDeleteRenderbuffers(1, &hdrDepth_);
    glDeleteVertexArrays(1, &emptyVao_);
    shadowFbo_ = hdrFbo_ = shadowTex_ = hdrTex_ = hdrDepth_ = 0;
}
void Renderer::drawMesh(int m) {
    glBindVertexArray(meshes_[m].vao); glDrawElements(GL_TRIANGLES, meshes_[m].count, GL_UNSIGNED_SHORT, nullptr);
}
void Renderer::render(const std::vector<RenderItem>& items, const Mat4& view, const Mat4& proj, Vec3 camPos, Vec3 lightDir) {
    lightDir = normalize(lightDir);
    Mat4 lightVP = Mat4::ortho(-20, 20, -20, 20, 1, 70) * Mat4::lookAt(lightDir * -30.f, Vec3(0, 0, 0), Vec3(0, 1, 0));
    Mat4 vp = proj * view;
    glDisable(GL_CULL_FACE); glEnable(GL_DEPTH_TEST);
    // shadow pass
    glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_); glViewport(0, 0, kShadow, kShadow);
    glClear(GL_DEPTH_BUFFER_BIT); glUseProgram(progDepth_);
    glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(2.f, 4.f);
    glUniformMatrix4fv(glGetUniformLocation(progDepth_, "uLightVP"), 1, GL_FALSE, lightVP.data());
    GLint mLoc = glGetUniformLocation(progDepth_, "uModel");
    for (const auto& it : items) { glUniformMatrix4fv(mLoc, 1, GL_FALSE, it.model.data()); drawMesh(it.mesh); }
    glDisable(GL_POLYGON_OFFSET_FILL);
    // HDR scene pass
    glBindFramebuffer(GL_FRAMEBUFFER, hdrFbo_); glViewport(0, 0, w_, h_);
    glClearColor(0.05f, 0.07f, 0.12f, 1.f); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glUseProgram(progPbr_);
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, shadowTex_);
    glUniform1i(glGetUniformLocation(progPbr_, "uShadow"), 0);
    glUniformMatrix4fv(glGetUniformLocation(progPbr_, "uVP"), 1, GL_FALSE, vp.data());
    glUniformMatrix4fv(glGetUniformLocation(progPbr_, "uLightVP"), 1, GL_FALSE, lightVP.data());
    glUniform3f(glGetUniformLocation(progPbr_, "uCam"), camPos.x, camPos.y, camPos.z);
    glUniform3f(glGetUniformLocation(progPbr_, "uLightDir"), lightDir.x, lightDir.y, lightDir.z);
    glUniform3f(glGetUniformLocation(progPbr_, "uLightColor"), 3.2f, 3.0f, 2.7f);
    GLint model = glGetUniformLocation(progPbr_, "uModel"), alb = glGetUniformLocation(progPbr_, "uAlbedo"),
          met = glGetUniformLocation(progPbr_, "uMetal"), rou = glGetUniformLocation(progPbr_, "uRough");
    for (const auto& it : items) {
        glUniformMatrix4fv(model, 1, GL_FALSE, it.model.data());
        glUniform3f(alb, it.albedo.x, it.albedo.y, it.albedo.z); glUniform1f(met, it.metallic); glUniform1f(rou, it.roughness);
        drawMesh(it.mesh);
    }
    // tone map to backbuffer
    glBindFramebuffer(GL_FRAMEBUFFER, 0); glViewport(0, 0, w_, h_); glDisable(GL_DEPTH_TEST);
    glUseProgram(progPost_); glBindTexture(GL_TEXTURE_2D, hdrTex_);
    glUniform1i(glGetUniformLocation(progPost_, "uHdr"), 0);
    glBindVertexArray(emptyVao_); glDrawArrays(GL_TRIANGLES, 0, 3);
}
}
