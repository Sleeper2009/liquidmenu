// Animation kiểu 2 "Giọt nước": hai khối kính (giọt của nút + khối menu) hoà vào nhau, toàn bộ chạy bằng lò xo tắt dần.
// Tự viết theo nguyên lý hiệu ứng nút -> menu kiểu iOS 26: nút phình khi ấn, menu "chảy" ra từ nút rồi co ngược về.
// C thuần (không UIKit / CoreGraphics) nên chạy thử được trên máy tính. Mọi khung hình là hàm của thời gian (giải tích),
// nên không phụ thuộc tốc độ khung hình.
//
//   MỞ   : khối menu bắt đầu là một chấm tròn trong nút, vừa bay tới chỗ menu vừa lớn lên (rộng trước, cao sau), bị "hất" vọt
//          theo hướng mở rồi kéo về. Giọt của nút trôi theo 25% quãng đường rồi teo đi; hai khối dính nhau bằng smooth-union
//          (độ dính 20 pt, sau 0,21 s giảm về 0).
//   ĐÓNG : chỉ đổi ĐÍCH của các lò xo, giữ nguyên vị trí + vận tốc đang có -> đóng khi đang mở dở vẫn liền mạch.
//   ẤN   : phóng 1 + 16 / cạnh dài (lò xo 0,262 / 0,625), nhả tay nảy về (0,4 / 0,375).
#ifndef LGDROP_H
#define LGDROP_H
#include <math.h>
#include "LGPlan.h"   // LGBox

#define LGDROP_OPEN_DUR 0.60
#define LGDROP_CLOSE_T  0.545

// ------------------------------------------------------------------ lò xo
typedef struct { double x, v, to, resp, z; } LGDSpring;   // vị trí, vận tốc, đích, response (s), tỉ lệ giảm chấn

static inline double lgd_clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline double lgd_lerp(double a, double b, double t) { return a + (b - a) * t; }
static inline double lgd_ss(double a, double b, double x) { double t = lgd_clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }

// Nghiệm chính xác của dao động tắt dần sau h giây.
static inline void lgd_advance(LGDSpring *s, double h) {
    if (h <= 0 || s->resp <= 0) return;
    double w = 6.283185307179586 / s->resp, z = s->z, d = s->x - s->to, v = s->v, x, nv;
    if (z < 0.9999) {
        double wd = w * sqrt(1 - z * z), e = exp(-z * w * h), c = (v + z * w * d) / wd, cs = cos(wd * h), sn = sin(wd * h);
        x = e * (d * cs + c * sn);
        nv = e * ((c * wd - z * w * d) * cs - (d * wd + z * w * c) * sn);
    } else {                       // giảm chấn tới hạn
        double b = v + w * d, e = exp(-w * h);
        x = (d + b * h) * e;
        nv = (b - w * (d + b * h)) * e;
    }
    s->x = s->to + x;
    s->v = nv;
}

static inline void lgd_retarget(LGDSpring *s, double to, double resp, double z) { s->to = to; s->resp = resp; s->z = z; }

// Chạy t giây; tại giây thứ at (nếu at >= 0) đổi đích.
static inline void lgd_run(LGDSpring *s, double t, double at, double to, double resp, double z) {
    if (at < 0 || t <= at) { lgd_advance(s, t); return; }
    lgd_advance(s, at);
    lgd_retarget(s, to, resp, z);
    lgd_advance(s, t - at);
}

// Phần còn lại (1 -> 0, vận tốc đầu 0) của một lò xo sau t giây.
static inline double lgd_free(double t, double resp, double z) {
    LGDSpring s = { 1, 0, 0, resp, z };
    lgd_advance(&s, t);
    return s.x;
}

// ------------------------------------------------------------------ ấn nút
// Hệ số phóng to của nút khi ấn: nút nhỏ phình nhiều, khối to phình ít.
static inline double lgd_press_scale(double w, double h) {
    double mx = fmax(w, h), mn = fmin(w, h);
    if (mx <= 0) return 1;
    double t = mx >= 120 ? lgd_clamp((mn - 44) / 116, 0, 1) : 0;
    return 1 + (16 - 12 * t) / mx;
}
static inline double lgd_press_in(double t, double target) { return t <= 0 ? 1 : target + (1 - target) * lgd_free(t, 0.262, 0.625); }
static inline double lgd_press_out(double t, double from) { return t <= 0 ? from : 1 + (from - 1) * lgd_free(t, 0.4, 0.375); }
static inline double lgd_press_glow(double t) { return t <= 0 ? 0 : 1 - lgd_free(t, 0.1, 1.0); }

// Kéo ngón tay khi đang giữ: nút nhích theo (tối đa 32 pt) và giãn theo hướng kéo, bóp ở hướng kia.
// (px, py) = vị trí ngón tay, (ox, oy) = chỗ chạm, cùng theo toạ độ của nút (gốc = góc trái-trên, rộng w, cao h).
typedef struct { double dx, dy, sx, sy; } LGDDrag;
static inline LGDDrag lgd_drag(double px, double py, double ox, double oy, double w, double h) {
    double mx = fmax(w, h), mn = fmin(w, h);
    double thr = mx < 120 ? 2000 : 6000 + 18000 * lgd_clamp((mn - 44) / 116, 0, 1);
    double ax = (fabs(px - ox) - 0.75 * fabs(lgd_clamp(px, 0, w) - lgd_clamp(ox, 0, w))) / thr;
    double ay = (fabs(py - oy) - 0.75 * fabs(lgd_clamp(py, 0, h) - lgd_clamp(oy, 0, h))) / thr;
    double nx = (px > ox ? 1 : (px < ox ? -1 : 0)) * fmin(32 / fmax(w, 1), ax);
    double ny = (py > oy ? 1 : (py < oy ? -1 : 0)) * fmin(32 / fmax(h, 1), ay);
    double strain = fabs(nx) - fabs(ny);
    LGDDrag d = { w * nx, h * ny, fmax(0.5, 1 + strain), fmax(0.5, 1 - strain) };
    return d;
}

// ------------------------------------------------------------------ morph nút <-> menu
typedef struct {
    LGBox src, dst;     // khung nút (hoặc viên thuốc) và khung menu cuối, toạ độ cửa sổ
    double R;           // bo góc cuối của menu
    int up;             // 1 = menu bung lên trên nút
    double press;       // độ phình còn lại của nút lúc bắt đầu morph (0,3 = đang to hơn 30%)
} LGDropGeom;

typedef struct {
    LGBox body;         // khối menu
    double r;           // bo góc khối menu
    LGBox drop;         // giọt của nút (w = 0: đã biến mất)
    double k;           // độ dính giữa hai khối (pt)
    double cs;          // phóng to nội dung
    double blur, ca;    // độ mờ / độ rõ nội dung 0..1
    double icx, icy;    // tâm icon của nút
    double is, ia;      // tỉ lệ / độ rõ icon
    double alpha;       // độ đặc khối kính
} LGDropFrame;

typedef struct { LGDSpring open, kick, gkick, scale, label, trig, round, unite; } LGDropState;

static inline LGDropState lgd_open_state(double t) {
    LGDropState s = {
        .open  = { 0, 0,  1, 0.35, 0.75 }, .kick  = { 0, 0, 1, 0.14, 1.0 },  .gkick = { 0, 0, 0, 0.49, 0.8 },
        .scale = { 1, 0,  2, 0.21, 1.0 },  .label = { 0, 0, 1, 0.21, 1.0 },  .trig  = { 1, 0, 0, 0.35, 0.75 },
        .round = { 0, 0,  1, 0.35, 0.75 }, .unite = { 0, 0, 20, 0.07, 1.0 },
    };
    lgd_run(&s.open, t, -1, 0, 0, 0);
    lgd_run(&s.kick, t, 0.07, 0, 0.35, 0.75);
    lgd_run(&s.gkick, t, -1, 0, 0, 0);
    lgd_run(&s.scale, t, 0.084, 1, 0.315, 0.8);
    lgd_run(&s.label, t, -1, 0, 0, 0);
    lgd_run(&s.trig, t, -1, 0, 0, 0);
    lgd_run(&s.round, t, 0.07, 0, 0.35, 0.75);
    lgd_run(&s.unite, t, 0.21, 0, 0.42, 1.0);
    return s;
}

static inline void lgd_close_state(LGDropState *s, double t) {
    lgd_retarget(&s->open, 0, 0.49, 0.8);
    lgd_retarget(&s->kick, 1, 0.14, 1.0);
    lgd_retarget(&s->gkick, 1, 0.49, 0.8);
    lgd_retarget(&s->scale, 2, 0.21, 1.0);
    lgd_retarget(&s->label, 0, 0.114, 1.0);
    lgd_retarget(&s->trig, 1, 0.49, 0.8);
    lgd_retarget(&s->round, 1, 0.49, 0.8);
    lgd_retarget(&s->unite, 20, 0.07, 1.0);
    lgd_run(&s->open, t, -1, 0, 0, 0);
    lgd_run(&s->kick, t, 0.07, 0, 0.49, 0.8);
    lgd_run(&s->gkick, t, 0.105, 0, 0.49, 0.8);
    lgd_run(&s->scale, t, 0.07, 1, 0.315, 0.8);
    lgd_run(&s->label, t, -1, 0, 0, 0);
    lgd_run(&s->trig, t, -1, 0, 0, 0);
    lgd_run(&s->round, t, -1, 0, 0, 0);
    lgd_run(&s->unite, t, 0.07, 0, 0.42, 1.0);
}

static inline LGBox lgd_box(double cx, double cy, double w, double h) { LGBox b = { cx - w / 2, cy - h / 2, w, h }; return b; }
static inline LGBox lgd_box_mix(LGBox a, LGBox b, double t) {
    LGBox r = { lgd_lerp(a.x, b.x, t), lgd_lerp(a.y, b.y, t), lgd_lerp(a.w, b.w, t), lgd_lerp(a.h, b.h, t) };
    return r;
}

// Chấm tròn nằm giữa nút = hình xuất phát / kết thúc của khối menu.
static inline double lgd_seed(const LGDropGeom *g) { return g->src.w * 0.5 / fmax(fmax(g->dst.w, g->dst.h), 1); }

static inline LGDropFrame lgd_frame(const LGDropGeom *g, const LGDropState *s, double pm) {
    LGDropFrame f;
    double sx = g->src.x + g->src.w / 2, sy = g->src.y + g->src.h / 2;
    double dx = g->dst.x + g->dst.w / 2 - sx, dy = g->dst.y + g->dst.h / 2 - sy;
    double o = fmax(s->open.x, 0), dir = g->up ? -1 : 1;
    double s0 = lgd_seed(g), sc = s0 + (1 - s0) * o;
    double dirF = lgd_clamp((g->dst.h - 60) / 140, 0.5, 1) * dir;

    // khối menu: rộng theo tỉ lệ chung, cao đi từ "vuông" tới cao thật
    double w = g->dst.w * sc + (pm - 1) * g->src.w;
    double h = lgd_lerp(g->dst.w, g->dst.h, o) * sc + (pm - 1) * g->src.h;
    w = fmax(w, 1); h = fmax(h, 1);
    double cx = sx + dx * o, cy = sy + dy * o + 80 * dirF * s->kick.x * sc;
    f.body = lgd_box(cx, cy, w, h);
    double half = fmin(w, h) / 2;
    f.r = fmax(0, fmin(half, lgd_lerp(g->R, g->dst.w, lgd_clamp(s->round.x, 0, 1)) * sc));

    // giọt của nút
    double ss = lgd_ss(0, 1, (o - 0.06) / 0.2);
    double ds = 1 + ss * (s->trig.x - 1);
    double bw = g->src.w * pm * fmax(ds, 0), bh = g->src.h * pm * fmax(ds, 0);
    double bx = sx + dx * 0.25 * o, by = sy + dy * 0.25 * o - 40 * dirF * s->gkick.x * fmax(ds, 0);
    if (ds > 0.01) {
        // đang bay nhanh thì giọt bị kéo về phía khối menu để "cổ" không đứt sớm
        double vx = cx - bx, vy = cy - by, dist = hypot(vx, vy);
        double reach = 0.86 * (half + fmin(bw, bh) / 2);
        double pull = lgd_clamp(1 - reach / fmax(dist, 1), 0, 1) * lgd_clamp(fabs(s->open.v) / 3, 0, 1);
        bx += vx * pull; by += vy * pull;
        f.drop = lgd_box(bx, by, bw, bh);
    } else {
        f.drop = lgd_box(bx, by, 0, 0);
    }
    f.k = fmax(s->unite.x, 0) * lgd_ss(0, 1, (o - 0.0) / 0.06);

    f.cs = 1 + 0.3 * (s->scale.x - 1);
    f.blur = fmax(lgd_clamp(s->scale.x - 1, 0, 1), 1 - lgd_ss(0.3, 0.8, o));
    f.ca = pow(lgd_clamp(s->open.x, 0, 1), 1.2) * lgd_clamp(s->label.x, 0, 1);
    f.icx = bx; f.icy = by;
    f.is = fmax(ds, 0) * pm;
    f.ia = lgd_clamp(ds, 0, 1);
    f.alpha = 1;
    return f;
}

/// Khung hình pha MỞ tại t giây (đã nhân tốc độ). t >= LGDROP_OPEN_DUR: đúng khung menu.
static inline LGDropFrame LGDropOpen(const LGDropGeom *g, double t) {
    if (t < 0) t = 0;
    LGDropState s = lgd_open_state(fmin(t, LGDROP_OPEN_DUR));
    LGDropFrame f = lgd_frame(g, &s, 1 + g->press * lgd_free(t, 0.4, 0.375));
    double e = lgd_ss(0.48, LGDROP_OPEN_DUR, t);     // đoạn cuối: hạ cánh chính xác vào menu thật
    if (e > 0) {
        f.body = lgd_box_mix(f.body, g->dst, e);
        f.r = lgd_lerp(f.r, fmin(g->R, fmin(g->dst.w, g->dst.h) / 2), e);
        f.k *= 1 - e; f.cs = lgd_lerp(f.cs, 1, e); f.blur *= 1 - e; f.ca = lgd_lerp(f.ca, 1, e);
        if (e >= 1) { f.drop.w = f.drop.h = 0; f.ia = 0; }
    }
    return f;
}

/// Khung hình pha ĐÓNG tại t giây kể từ lúc đóng; openT = đã mở được bao lâu (mở xong hẳn: truyền số lớn, vd 5).
static inline LGDropFrame LGDropClose(const LGDropGeom *g, double openT, double t) {
    t = lgd_clamp(t, 0, LGDROP_CLOSE_T);
    LGDropState s = lgd_open_state(openT);
    lgd_close_state(&s, t);
    double pm = openT < LGDROP_OPEN_DUR ? 1 + g->press * lgd_free(openT, 0.4, 0.375) * lgd_free(t, 0.2, 1.0) : 1;
    LGDropFrame f = lgd_frame(g, &s, pm);
    double a = lgd_ss(0.48, LGDROP_OPEN_DUR, openT) * (1 - lgd_ss(0, 0.06, t));
    if (a > 0) {       // đóng khi đã (gần) mở xong: bắt đầu đúng từ khung đang thấy rồi mới theo lò xo
        f.body = lgd_box_mix(f.body, g->dst, a);
        f.r = lgd_lerp(f.r, fmin(g->R, fmin(g->dst.w, g->dst.h) / 2), a);
    }
    double e = lgd_ss(LGDROP_CLOSE_T - 0.14, LGDROP_CLOSE_T, t);     // đoạn cuối: về đúng nút
    if (e > 0) {
        double s0 = lgd_seed(g), sx = g->src.x + g->src.w / 2, sy = g->src.y + g->src.h / 2;
        LGBox seed = lgd_box(sx, sy, fmax(g->dst.w * s0, 1), fmax(g->dst.w * s0, 1));
        f.body = lgd_box_mix(f.body, seed, e);
        f.r = lgd_lerp(f.r, fmin(f.body.w, f.body.h) / 2, e);
        f.drop = lgd_box_mix(f.drop, g->src, e);
        f.icx = lgd_lerp(f.icx, sx, e); f.icy = lgd_lerp(f.icy, sy, e);
        f.is = lgd_lerp(f.is, 1, e); f.ia = lgd_lerp(f.ia, 1, e);
        f.k *= 1 - e; f.ca *= 1 - e;
    }
    return f;
}
#endif
