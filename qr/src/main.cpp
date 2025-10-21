#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <cmath>
#include <vector>
#include <string>
#include <iostream>
#include <stdexcept>
#include <algorithm>
#include "qrcodegen.hpp"

struct ImageU8 {
    int width {0};
    int height {0};
    std::vector<unsigned char> pixels; // row-major, 1 byte per pixel
};

static ImageU8 makeSolid(int w, int h, unsigned char v) {
    ImageU8 img; img.width=w; img.height=h; img.pixels.assign(w*h, v); return img;
}

static void writePGM(const std::string& path, const ImageU8& img) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) throw std::runtime_error("Failed to open output PGM: " + path);
    std::fprintf(f, "P5\n%d %d\n255\n", img.width, img.height);
    std::fwrite(img.pixels.data(), 1, img.pixels.size(), f);
    std::fclose(f);
}

static ImageU8 readPGM(const std::string& path) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) throw std::runtime_error("Failed to open PGM: " + path);

    char magic[3] = {0};
    if (std::fread(magic, 1, 2, f) != 2 || magic[0] != 'P' || magic[1] != '5') {
        std::fclose(f);
        throw std::runtime_error("Unsupported PGM (expect binary P5)");
    }

    auto skipws = [&](int& c){
        c = std::fgetc(f);
        while (c == '#') { // comment line
            while (c != '\n' && c != EOF) c = std::fgetc(f);
            c = std::fgetc(f);
        }
        while (std::isspace(c)) c = std::fgetc(f);
    };

    int c;
    skipws(c);
    // read width
    int w = 0; while (!std::isspace(c)) { w = w*10 + (c - '0'); c = std::fgetc(f);} 
    skipws(c);
    int h = 0; while (!std::isspace(c)) { h = h*10 + (c - '0'); c = std::fgetc(f);} 
    skipws(c);
    int maxv = 0; while (!std::isspace(c)) { maxv = maxv*10 + (c - '0'); c = std::fgetc(f);} 
    if (maxv != 255) { std::fclose(f); throw std::runtime_error("PGM max value must be 255"); }
    // consume single whitespace after header
    if (c != '\n' && c != ' ') { /* ok */ }

    ImageU8 img; img.width=w; img.height=h; img.pixels.resize((size_t)w*h);
    size_t read = std::fread(img.pixels.data(), 1, img.pixels.size(), f);
    std::fclose(f);
    if (read != img.pixels.size()) throw std::runtime_error("PGM truncated");
    return img;
}

static inline unsigned char clampU8(int v){ return (unsigned char)std::min(255, std::max(0, v)); }

// Nearest-neighbor sample from grayscale image with clamp border
static inline unsigned char sampleNearest(const ImageU8& img, float x, float y) {
    int xi = (int)std::round(x);
    int yi = (int)std::round(y);
    xi = std::min(std::max(0, xi), img.width - 1);
    yi = std::min(std::max(0, yi), img.height - 1);
    return img.pixels[yi * img.width + xi];
}

// Radial undistortion (Brown–Conrady radial only):
// x_d = x_n (1 + k1 r^2 + k2 r^4 + k3 r^6)
// y_d = y_n (1 + k1 r^2 + k2 r^4 + k3 r^6)
// We compute inverse mapping by iteratively finding x_n,y_n for each output pixel.
static ImageU8 undistortRadial(const ImageU8& src, float cx, float cy, float fx, float fy,
                               float k1, float k2, float k3, int outW, int outH, int iters=5) {
    ImageU8 dst = makeSolid(outW, outH, 255);
    for (int v=0; v<outH; ++v) {
        for (int u=0; u<outW; ++u) {
            float x_n = ((float)u - cx) / fx;
            float y_n = ((float)v - cy) / fy;
            // Iterate to find distorted coords that map to normalized (x_n, y_n)
            float xd = x_n, yd = y_n;
            for (int i=0; i<iters; ++i) {
                float r2 = xd*xd + yd*yd;
                float radial = 1.0f + k1*r2 + k2*r2*r2 + k3*r2*r2*r2;
                if (radial == 0.0f) break;
                // forward: x_dist = x_n * radial; here we need inverse: x_n = x_dist / radial
                // so adjust xd,yd towards values whose forward mapping equals observed x_n,y_n
                float x_est = xd * radial;
                float y_est = yd * radial;
                // fixed-point like correction
                xd -= 0.5f * (x_est - x_n);
                yd -= 0.5f * (y_est - y_n);
            }
            float xs = xd * fx + cx;
            float ys = yd * fy + cy;
            dst.pixels[v*outW + u] = sampleNearest(src, xs, ys);
        }
    }
    return dst;
}

// Perspective warp using 3x3 homography H mapping dst->src
// coords are homogeneous: [x_src,y_src,w]^T = H * [x_dst,y_dst,1]^T
static ImageU8 warpPerspective(const ImageU8& src, const float H[9], int outW, int outH) {
    ImageU8 dst = makeSolid(outW, outH, 255);
    for (int y=0; y<outH; ++y) {
        for (int x=0; x<outW; ++x) {
            float X = (float)x, Y = (float)y;
            float xs = H[0]*X + H[1]*Y + H[2];
            float ys = H[3]*X + H[4]*Y + H[5];
            float ws = H[6]*X + H[7]*Y + H[8];
            if (ws != 0.0f) { xs /= ws; ys /= ws; }
            dst.pixels[y*outW + x] = sampleNearest(src, xs, ys);
        }
    }
    return dst;
}

// Compute homography from 4 correspondences using direct solution (dst->src)
// pts: (xd,yd) in destination maps to (xs,ys) in source
static void computeHomography4pts(const float dstPts[8], const float srcPts[8], float H[9]) {
    // Solve A h = b, h has 8 unknowns (h33=1)
    // For each correspondence: [x y 1 0 0 0 -x xs -y xs] * h = xs; similarly for ys
    float A[8][8] = {0};
    float b[8] = {0};
    for (int i=0; i<4; ++i) {
        float x = dstPts[2*i+0];
        float y = dstPts[2*i+1];
        float xs = srcPts[2*i+0];
        float ys = srcPts[2*i+1];
        int r = 2*i;
        A[r][0]=x; A[r][1]=y; A[r][2]=1; A[r][3]=0; A[r][4]=0; A[r][5]=0; A[r][6]=-x*xs; A[r][7]=-y*xs; b[r]=xs;
        ++r;
        A[r][0]=0; A[r][1]=0; A[r][2]=0; A[r][3]=x; A[r][4]=y; A[r][5]=1; A[r][6]=-x*ys; A[r][7]=-y*ys; b[r]=ys;
    }
    // Solve 8x8 via Gaussian elimination
    float M[8][9];
    for (int i=0;i<8;++i){ for(int j=0;j<8;++j) M[i][j]=A[i][j]; M[i][8]=b[i]; }
    for (int col=0; col<8; ++col) {
        // pivot
        int piv = col;
        for (int r=col+1;r<8;++r) if (std::fabs(M[r][col])>std::fabs(M[piv][col])) piv=r;
        if (std::fabs(M[piv][col])<1e-9f) throw std::runtime_error("Singular matrix computing homography");
        if (piv!=col) for(int j=col;j<9;++j) std::swap(M[piv][j], M[col][j]);
        float inv = 1.0f/M[col][col];
        for (int j=col;j<9;++j) M[col][j]*=inv;
        for (int r=0;r<8;++r) if(r!=col){ float f=M[r][col]; for(int j=col;j<9;++j) M[r][j]-=f*M[col][j]; }
    }
    float h[9];
    h[0]=M[0][8]; h[1]=M[1][8]; h[2]=M[2][8]; h[3]=M[3][8]; h[4]=M[4][8]; h[5]=M[5][8]; h[6]=M[6][8]; h[7]=M[7][8]; h[8]=1.0f;
    for (int i=0;i<9;++i) H[i]=h[i];
}

static ImageU8 renderQR(const std::string& text, int moduleSize, int borderModules, int& modulesOut) {
    using qrcodegen::QrCode;
    using qrcodegen::QrSegment;
    const QrCode qr = QrCode::encodeText(text.c_str(), QrCode::Ecc::MEDIUM);
    const int m = qr.getSize();
    modulesOut = m;
    const int outSize = (m + 2*borderModules) * moduleSize;
    ImageU8 img = makeSolid(outSize, outSize, 255);
    for (int y = 0; y < m; ++y) {
        for (int x = 0; x < m; ++x) {
            const bool isBlack = qr.getModule(x, y);
            if (!isBlack) continue;
            for (int dy = 0; dy < moduleSize; ++dy) {
                const int yy = (borderModules + y) * moduleSize + dy;
                unsigned char* row = &img.pixels[yy * img.width];
                for (int dx = 0; dx < moduleSize; ++dx) {
                    const int xx = (borderModules + x) * moduleSize + dx;
                    row[xx] = 0;
                }
            }
        }
    }
    return img;
}

static void usage() {
    std::cout << "Usage:\n"
              << "  qr_tool gen <text> <out.pgm> [module=8] [border=4]\n"
              << "  qr_tool undistort <in.pgm> <out.pgm> cx cy fx fy k1 k2 [k3=0]\n"
              << "  qr_tool warp <in.pgm> <out.pgm> x0 y0 x1 y1 x2 y2 x3 y3 X0 Y0 X1 Y1 X2 Y2 X3 Y3 [outW outH]\n";
}

int main(int argc, char** argv){
    if (argc < 2) { usage(); return 1; }
    std::string cmd = argv[1];
    try {
        if (cmd == "gen") {
            if (argc < 4) { usage(); return 1; }
            std::string text = argv[2];
            std::string out = argv[3];
            int module = argc > 4 ? std::atoi(argv[4]) : 8;
            int border = argc > 5 ? std::atoi(argv[5]) : 4;
            int modules=0;
            ImageU8 img = renderQR(text, module, border, modules);
            writePGM(out, img);
            std::cerr << "Generated QR " << modules << "x" << modules << " -> " << img.width << "x" << img.height << " to " << out << "\n";
            return 0;
        } else if (cmd == "undistort") {
            if (argc < 10) { usage(); return 1; }
            std::string in = argv[2];
            std::string out = argv[3];
            float cx = std::atof(argv[4]);
            float cy = std::atof(argv[5]);
            float fx = std::atof(argv[6]);
            float fy = std::atof(argv[7]);
            float k1 = std::atof(argv[8]);
            float k2 = std::atof(argv[9]);
            float k3 = argc > 10 ? std::atof(argv[10]) : 0.0f;
            ImageU8 src = readPGM(in);
            ImageU8 dst = undistortRadial(src, cx, cy, fx, fy, k1, k2, k3, src.width, src.height);
            writePGM(out, dst);
            return 0;
        } else if (cmd == "warp") {
            if (argc < 20) { usage(); return 1; }
            std::string in = argv[2];
            std::string out = argv[3];
            float dstPts[8];
            float srcPts[8];
            for (int i=0;i<4;++i){ dstPts[2*i]=std::atof(argv[4+2*i]); dstPts[2*i+1]=std::atof(argv[5+2*i]); }
            for (int i=0;i<4;++i){ srcPts[2*i]=std::atof(argv[12+2*i]); srcPts[2*i+1]=std::atof(argv[13+2*i]); }
            int outW = argc > 20 ? std::atoi(argv[20]) : 512;
            int outH = argc > 21 ? std::atoi(argv[21]) : 512;
            ImageU8 src = readPGM(in);
            float H[9];
            computeHomography4pts(dstPts, srcPts, H);
            ImageU8 dst = warpPerspective(src, H, outW, outH);
            writePGM(out, dst);
            return 0;
        } else {
            usage();
            return 1;
        }
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << "\n";
        return 2;
    }
}
