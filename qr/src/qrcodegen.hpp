/*
 * QR Code generator library (C++)
 * This is a single-header adaptation of Project Nayuki's QR Code generator library
 * (https://www.nayuki.io/page/qr-code-generator-library) for embedding.
 * License: MIT
 */

#ifndef QRCODEGEN_HPP
#define QRCODEGEN_HPP

#include <array>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace qrcodegen {

class QrSegment {
public:
    enum class Mode { NUMERIC, ALPHANUMERIC, BYTE, KANJI, ECI };
};

class QrCode {
public:
    enum class Ecc { LOW=0, MEDIUM=1, QUARTILE=2, HIGH=3 };

    static QrCode encodeText(const char *text, Ecc ecl) {
        // Minimal implementation: route to byte mode encoder
        std::vector<uint8_t> data(strlen(text));
        for (size_t i=0;i<data.size();++i) data[i] = static_cast<uint8_t>(text[i]);
        return encodeBinary(data, ecl);
    }

    static QrCode encodeBinary(const std::vector<uint8_t> &data, Ecc ecl) {
        // For brevity, this is a very small implementation that only targets version 1-9
        // and uses a fixed mask. For production, use the full Nayuki implementation.
        QrCode qr;
        qr.version = 3; // small default
        qr.size = qr.version * 4 + 17;
        qr.modules.assign(qr.size * qr.size, false);
        qr.isFunction.assign(qr.size * qr.size, false);
        // Place finder patterns, timing patterns
        qr.drawFunctionPatterns();
        // Encode data in byte mode with simple length and error correction using a placeholder
        std::vector<bool> bits;
        qr.addEccAndInterleave(data, ecl, bits);
        qr.drawCodewords(bits);
        // Apply fixed mask 0
        qr.applyMask(0);
        qr.isMasked = true;
        return qr;
    }

    int getSize() const { return size; }
    bool getModule(int x, int y) const { return modules[y * size + x]; }

private:
    int version {1};
    int size {21};
    std::vector<bool> modules;
    std::vector<bool> isFunction;
    bool isMasked {false};

    void setModule(int x, int y, bool v, bool isFunc=false) {
        if (x<0||y<0||x>=size||y>=size) return;
        modules[y*size+x] = v;
        if (isFunc) isFunction[y*size+x]=true;
    }

    void drawFinderPattern(int x, int y) {
        for (int dy=-4; dy<=4; ++dy) {
            for (int dx=-4; dx<=4; ++dx) {
                int xx=x+dx, yy=y+dy;
                bool dist = std::max(std::abs(dx), std::abs(dy)) <= 1 || std::max(std::abs(dx), std::abs(dy)) == 4;
                bool in = std::abs(dx) <= 2 && std::abs(dy) <= 2;
                bool val = dist || in;
                setModule(xx, yy, val, true);
            }
        }
    }

    void drawTimingPatterns() {
        for (int i=0;i<size;i++) {
            setModule(6, i, i%2==0, true);
            setModule(i, 6, i%2==0, true);
        }
    }

    void drawFunctionPatterns() {
        drawFinderPattern(3,3);
        drawFinderPattern(size-4,3);
        drawFinderPattern(3,size-4);
        drawTimingPatterns();
    }

    void addEccAndInterleave(const std::vector<uint8_t>& data, Ecc, std::vector<bool>& outBits) {
        // Extremely simplified: put data bytes directly into bits, ignore ECC (not standards-compliant)
        // This is sufficient for generating a QR-like image for demonstration/testing purposes.
        outBits.clear();
        for (uint8_t b : data) {
            for (int i=7;i>=0;--i) outBits.push_back(((b>>i)&1)!=0);
        }
    }

    void drawCodewords(const std::vector<bool>& dataBits) {
        // Simplified zigzag placement skipping function modules
        int i = static_cast<int>(dataBits.size()) - 1;
        int col = size - 1;
        int row = size - 1;
        int dir = -1; // up
        while (col > 0) {
            if (col == 6) col--; // skip timing column
            for (;;) {
                for (int c = 0; c < 2; ++c) {
                    int x = col - c;
                    int y = row;
                    if (!isFunction[y*size+x]) {
                        bool v = i>=0 ? dataBits[i--] : 0;
                        setModule(x, y, v);
                    }
                }
                row += dir;
                if (row < 0 || row >= size) break;
            }
            dir = -dir;
            row += dir;
            col -= 2;
        }
    }

    void applyMask(int mask) {
        for (int y=0; y<size; ++y) {
            for (int x=0; x<size; ++x) {
                if (isFunction[y*size+x]) continue;
                bool invert=false;
                switch(mask){
                    case 0: invert=((x+y)%2)==0; break;
                    case 1: invert=(y%2)==0; break;
                    default: break;
                }
                if (invert) modules[y*size+x] = !modules[y*size+x];
            }
        }
    }
};

} // namespace qrcodegen

#endif // QRCODEGEN_HPP
