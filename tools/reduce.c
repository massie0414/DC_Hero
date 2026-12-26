/*
 * reduce.c - 高ポリゴンモデルをドリームキャスト向けに減らす PC 用ツール
 * (convert.py から呼ばれる)
 *
 *   1. 同じ位置の頂点をまとめる
 *   2. QEM (二次誤差) で辺を縮約し、目標のポリゴン数まで減らす
 *   3. UV を展開し直し、元モデルの色をテクスチャに焼き付ける
 *      (元の UV は細切れで、そのままでは縮約できないため)
 *   4. トライアングルストリップにまとめる
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct { double x, y, z; } V;
static V vec(double x, double y, double z) { V v = { x, y, z }; return v; }
static V add(V a, V b) { return vec(a.x + b.x, a.y + b.y, a.z + b.z); }
static V sub(V a, V b) { return vec(a.x - b.x, a.y - b.y, a.z - b.z); }
static V mul(V a, double s) { return vec(a.x * s, a.y * s, a.z * s); }
static double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V cross(V a, V b) { return vec(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static double len(V a) { return sqrt(dot(a, a)); }
static V norm(V a) { double l = len(a); return l > 1e-20 ? mul(a, 1 / l) : vec(0, 1, 0); }
static void *xalloc(size_t n) { void *p = calloc(1, n ? n : 1); if(!p) { fprintf(stderr, "out of memory\n"); exit(1); } return p; }
static void need(int ok, const char *msg) { if(!ok) { fprintf(stderr, "reduce: %s\n", msg); exit(1); } }

enum { KIND_BODY, KIND_CAPE, KIND_HEAD, KIND_HAND };
#define MAXB 64

/* ---- 入力 ---- */
static int hv, hf, tw, th, nbone, target;
static float *hp, *hn, *huv, *hw;
static uint8_t *hj, *base, *orm;
static uint32_t *hi;
static int32_t kind[MAXB];
static V hpos(int v) { return vec(hp[v * 3], hp[v * 3 + 1], hp[v * 3 + 2]); }
static V hnrm(int v) { return vec(hn[v * 3], hn[v * 3 + 1], hn[v * 3 + 2]); }

/* ---- 縮約中のメッシュ ---- */
typedef struct { double q[10]; } Q;
typedef struct { int *d, n, cap; } List;
static int mv, mf, alive;
static V *mp;
static Q *mq;
static float (*mw)[MAXB];     /* ボーンの重み */
static int (*mt)[3];
static List *vf;              /* 頂点につながる面 */
static int *ver;
static uint8_t *dead;

static void push(List *l, int v) {
    if(l->n == l->cap) { l->cap = l->cap ? l->cap * 2 : 8; l->d = realloc(l->d, l->cap * sizeof(int)); need(l->d != NULL, "out of memory"); }
    l->d[l->n++] = v;
}
static void addplane(Q *q, V n, double d, double w) {
    double p[4] = { n.x, n.y, n.z, d };
    int i, j, k = 0;
    for(i = 0; i < 4; i++) for(j = i; j < 4; j++) q->q[k++] += p[i] * p[j] * w;
}
static double evalq(const Q *q, V p) {
    const double *a = q->q;
    double e = a[0]*p.x*p.x + 2*a[1]*p.x*p.y + 2*a[2]*p.x*p.z + 2*a[3]*p.x + a[4]*p.y*p.y + 2*a[5]*p.y*p.z + 2*a[6]*p.y + a[7]*p.z*p.z + 2*a[8]*p.z + a[9];
    return e > 0 ? e : 0;
}
static double kindweight(int v, int k) { double s = 0; int b; for(b = 0; b < nbone; b++) if(kind[b] == k) s += mw[v][b]; return s; }

/* 辺 a-b を縮約するときの費用と、残す点の位置 (a から b への割合) */
static double cost(int a, int b, V *out) {
    Q q; int i; double best = 1e30, l = len(sub(mp[a], mp[b])), dw = 0, cape, wsum;
    for(i = 0; i < 10; i++) q.q[i] = mq[a].q[i] + mq[b].q[i];
    { /* 最適な位置を解く */
        const double *m = q.q;
        double c0 = m[4]*m[7]-m[5]*m[5], c1 = m[2]*m[5]-m[1]*m[7], c2 = m[1]*m[5]-m[2]*m[4], det = m[0]*c0 + m[1]*c1 + m[2]*c2;
        double tr = m[0] + m[4] + m[7];
        if(fabs(det) > 1e-4 * tr * tr * tr) {
            V p = vec(-(c0*m[3] + c1*m[6] + c2*m[8]) / det,
                      -(c1*m[3] + (m[0]*m[7]-m[2]*m[2])*m[6] + (m[1]*m[2]-m[0]*m[5])*m[8]) / det,
                      -(c2*m[3] + (m[1]*m[2]-m[0]*m[5])*m[6] + (m[0]*m[4]-m[1]*m[1])*m[8]) / det);
            if(len(sub(p, mul(add(mp[a], mp[b]), .5))) < l) { best = evalq(&q, p); *out = p; }
        }
    }
    if(best > 1e29) for(i = 0; i <= 4; i++) {
        V p = add(mp[a], mul(sub(mp[b], mp[a]), i / 4.0)); double e = evalq(&q, p);
        if(e < best) { best = e; *out = p; }
    }
    for(i = 0; i < nbone; i++) dw += fabs(mw[a][i] - mw[b][i]);
    cape = (kindweight(a, KIND_CAPE) + kindweight(b, KIND_CAPE)) / 2;
    wsum = 1 + 9 * (kindweight(a, KIND_HEAD) + kindweight(b, KIND_HEAD)) / 2 + 2 * (kindweight(a, KIND_HAND) + kindweight(b, KIND_HAND)) / 2;
    /* 平らなマントも、なめらかに曲がるだけの分割を残す。関節をまたぐ縮約も避ける */
    return best * wsum + l * l * l * l * (1e-6 + 6e-5 * cape) + l * l * dw * dw * 2e-7;
}

typedef struct { double c; int a, b, va, vb; } Item;
static Item *heap; static int hn_, hcap;
static void hpush(Item x) {
    int i = hn_++;
    if(hn_ > hcap) { hcap = hcap ? hcap * 2 : 1 << 20; heap = realloc(heap, hcap * sizeof(Item)); need(heap != NULL, "out of memory"); }
    while(i && heap[(i - 1) / 2].c > x.c) { heap[i] = heap[(i - 1) / 2]; i = (i - 1) / 2; }
    heap[i] = x;
}
static Item hpop(void) {
    Item r = heap[0], x = heap[--hn_]; int i = 0;
    for(;;) { int c = i * 2 + 1; if(c >= hn_) break; if(c + 1 < hn_ && heap[c + 1].c < heap[c].c) c++; if(heap[c].c >= x.c) break; heap[i] = heap[c]; i = c; }
    if(hn_) heap[i] = x;
    return r;
}
static void pushedge(int a, int b) { V p; Item x; x.a = a; x.b = b; x.va = ver[a]; x.vb = ver[b]; x.c = cost(a, b, &p); hpush(x); }

static int *mark, stamp;
static int neighbours(int v, int *out) {
    int i, k, n = 0; stamp++; mark[v] = stamp;
    for(i = 0; i < vf[v].n; i++) for(k = 0; k < 3; k++) { int u = mt[vf[v].d[i]][k]; if(mark[u] != stamp) { mark[u] = stamp; out[n++] = u; } }
    return n;
}
static int flips(int v, int other, V p) {
    int i, k;
    for(i = 0; i < vf[v].n; i++) {
        int *t = mt[vf[v].d[i]]; V o[3], q[3], a, b;
        if(t[0] == other || t[1] == other || t[2] == other) continue;
        for(k = 0; k < 3; k++) { o[k] = mp[t[k]]; q[k] = t[k] == v ? p : o[k]; }
        a = cross(sub(o[1], o[0]), sub(o[2], o[0])); b = cross(sub(q[1], q[0]), sub(q[2], q[0]));
        if(dot(norm(a), norm(b)) < .25) return 1;
        { double e = len(sub(q[1], q[0])), f = len(sub(q[2], q[1])), g = len(sub(q[0], q[2])), m = fmax(e, fmax(f, g)); if(len(b) < .04 * m * m) return 1; } /* 細長すぎる三角形 */
    }
    return 0;
}
static int cmpv(const void *a, const void *b) { return memcmp(hp + 3 * *(const int *)a, hp + 3 * *(const int *)b, 12); }

/* つながっていない小さなかけらを捨てる */
static int uf(int *p, int x) { while(p[x] != x) x = p[x] = p[p[x]]; return x; }
static void dropbits(void) {
    int *p = xalloc(mv * sizeof(int)), *n = xalloc(mv * sizeof(int)), i, parts = 0, drop = 0;
    for(i = 0; i < mv; i++) p[i] = i;
    for(i = 0; i < mf; i++) { p[uf(p, mt[i][0])] = uf(p, mt[i][1]); p[uf(p, mt[i][1])] = uf(p, mt[i][2]); }
    for(i = 0; i < mf; i++) n[uf(p, mt[i][0])]++;
    for(i = 0; i < mv; i++) if(n[i]) { parts++; if(n[i] > 300) printf("  part: %d tris\n", n[i]); }
    for(i = 0; i < mf; i++) if(n[uf(p, mt[i][0])] < 60) { dead[i] = 1; alive--; drop++; }
    printf("  %d parts, dropped %d tris in tiny parts\n", parts, drop);
    free(p); free(n);
}

static void simplify(void) {
    int i, k, *ord = xalloc(hv * sizeof(int)), *map = xalloc(hv * sizeof(int)), na[4096], nb[4096];
    for(i = 0; i < hv; i++) ord[i] = i;
    qsort(ord, hv, sizeof(int), cmpv);
    mp = xalloc(hv * sizeof(V)); mw = xalloc(hv * sizeof(*mw));
    for(i = 0; i < hv; i++) {
        int v = ord[i];
        if(!i || memcmp(hp + 3 * v, hp + 3 * ord[i - 1], 12)) { mp[mv] = hpos(v); for(k = 0; k < 4; k++) mw[mv][hj[v * 4 + k]] += hw[v * 4 + k]; mv++; }
        map[v] = mv - 1;
    }
    mq = xalloc(mv * sizeof(Q)); vf = xalloc(mv * sizeof(List)); ver = xalloc(mv * sizeof(int)); mark = xalloc(mv * sizeof(int));
    mt = xalloc(hf * sizeof(*mt)); dead = xalloc(hf);
    for(i = 0; i < hf; i++) { int a = map[hi[i*3]], b = map[hi[i*3+1]], c = map[hi[i*3+2]]; if(a == b || b == c || a == c) continue; mt[mf][0] = a; mt[mf][1] = b; mt[mf][2] = c; mf++; }
    alive = mf;
    dropbits();
    for(i = 0; i < mf; i++) if(!dead[i]) {
        V a = mp[mt[i][0]], n = cross(sub(mp[mt[i][1]], a), sub(mp[mt[i][2]], a)); double ar = len(n) / 2; n = norm(n);
        for(k = 0; k < 3; k++) { push(&vf[mt[i][k]], i); addplane(&mq[mt[i][k]], n, -dot(n, a), ar); }
    }
    for(i = 0; i < mf; i++) if(!dead[i]) for(k = 0; k < 3; k++) { int a = mt[i][k], b = mt[i][(k + 1) % 3]; if(a < b) pushedge(a, b); }
    while(alive > target && hn_) {
        Item x = hpop(); int a = x.a, b = x.b, n1, n2, common = 0, shared = 0; V p; double c;
        if(x.va != ver[a] || x.vb != ver[b]) continue;
        if(vf[a].n > 1000 || vf[b].n > 1000) continue;
        n1 = neighbours(a, na); n2 = neighbours(b, nb); (void)n1; /* mark は b のもの */
        for(i = 0; i < n1; i++) if(mark[na[i]] == stamp && na[i] != b) common++;
        for(i = 0; i < vf[a].n; i++) { int *t = mt[vf[a].d[i]]; if(t[0] == b || t[1] == b || t[2] == b) shared++; }
        if(!shared || common > shared) continue;            /* 形のつながりが壊れる */
        c = cost(a, b, &p); (void)c;
        if(flips(a, b, p) || flips(b, a, p)) continue;
        { V e = sub(mp[b], mp[a]); double t = dot(sub(p, mp[a]), e) / fmax(dot(e, e), 1e-20); t = t < 0 ? 0 : t > 1 ? 1 : t; for(k = 0; k < nbone; k++) mw[a][k] = (float)(mw[a][k] * (1 - t) + mw[b][k] * t); }
        mp[a] = p; for(k = 0; k < 10; k++) mq[a].q[k] += mq[b].q[k];
        for(i = 0; i < vf[b].n; i++) {
            int f = vf[b].d[i], *t = mt[f];
            if(t[0] == a || t[1] == a || t[2] == a) { dead[f] = 1; alive--; continue; }
            for(k = 0; k < 3; k++) if(t[k] == b) t[k] = a;
            push(&vf[a], f);
        }
        vf[b].n = 0; ver[a]++; ver[b]++;
        for(i = k = 0; i < vf[a].n; i++) if(!dead[vf[a].d[i]]) vf[a].d[k++] = vf[a].d[i];
        vf[a].n = k;
        for(i = 0; i < n2; i++) { /* 面の減った隣の頂点も掃除 */
            List *l = &vf[nb[i]]; int m = 0, j; if(nb[i] == a) continue;
            for(j = 0; j < l->n; j++) if(!dead[l->d[j]]) l->d[m++] = l->d[j];
            l->n = m;
        }
        n1 = neighbours(a, na); for(i = 0; i < n1; i++) pushedge(a, na[i]);
    }
    { /* 詰める */
        int *m = xalloc(mv * sizeof(int)), nv = 0, nf = 0;
        for(i = 0; i < mv; i++) m[i] = -1;
        for(i = 0; i < mf; i++) if(!dead[i]) { for(k = 0; k < 3; k++) { int v = mt[i][k]; if(m[v] < 0) m[v] = 0; mt[nf][k] = v; } nf++; }
        for(i = 0; i < mv; i++) if(!m[i]) { mp[nv] = mp[i]; memmove(mw[nv], mw[i], sizeof(mw[0])); m[i] = nv++; }
        for(i = 0; i < nf; i++) for(k = 0; k < 3; k++) mt[i][k] = m[mt[i][k]];
        mv = nv; mf = nf; free(m);
    }
    free(ord); free(map);
}

/* ---- 元モデルの最も近い点を探す ---- */
#define CELL 0.012
static int gx, gy, gz, *ghead, *gnext, *gtri, gn;
static V gmin;
static void buildgrid(void) {
    V mx; int i, k, cap; gmin = mx = hpos(0);
    for(i = 0; i < hv; i++) { V p = hpos(i); gmin.x = fmin(gmin.x, p.x); gmin.y = fmin(gmin.y, p.y); gmin.z = fmin(gmin.z, p.z); mx.x = fmax(mx.x, p.x); mx.y = fmax(mx.y, p.y); mx.z = fmax(mx.z, p.z); }
    gx = (int)((mx.x - gmin.x) / CELL) + 1; gy = (int)((mx.y - gmin.y) / CELL) + 1; gz = (int)((mx.z - gmin.z) / CELL) + 1;
    ghead = xalloc((size_t)gx * gy * gz * sizeof(int)); for(i = 0; i < gx * gy * gz; i++) ghead[i] = -1;
    cap = hf * 12; gnext = xalloc(cap * sizeof(int)); gtri = xalloc(cap * sizeof(int));
    for(i = 0; i < hf; i++) {
        V a = hpos(hi[i*3]), lo = a, up = a; int x, y, z;
        for(k = 1; k < 3; k++) { V p = hpos(hi[i*3+k]); lo.x = fmin(lo.x, p.x); lo.y = fmin(lo.y, p.y); lo.z = fmin(lo.z, p.z); up.x = fmax(up.x, p.x); up.y = fmax(up.y, p.y); up.z = fmax(up.z, p.z); }
        for(z = (int)((lo.z - gmin.z) / CELL); z <= (int)((up.z - gmin.z) / CELL); z++)
        for(y = (int)((lo.y - gmin.y) / CELL); y <= (int)((up.y - gmin.y) / CELL); y++)
        for(x = (int)((lo.x - gmin.x) / CELL); x <= (int)((up.x - gmin.x) / CELL); x++) {
            int c = (z * gy + y) * gx + x; need(gn < cap, "grid overflow");
            gtri[gn] = i; gnext[gn] = ghead[c]; ghead[c] = gn++;
        }
    }
}
static double closest(V p, int f, double bc[3]) {
    V a = hpos(hi[f*3]), b = hpos(hi[f*3+1]), c = hpos(hi[f*3+2]), ab = sub(b, a), ac = sub(c, a), ap = sub(p, a), q;
    double d1 = dot(ab, ap), d2 = dot(ac, ap), d3, d4, d5, d6, va, vb, vc, u = 0, v = 0; V bp, cp;
    if(d1 <= 0 && d2 <= 0) goto done;
    bp = sub(p, b); d3 = dot(ab, bp); d4 = dot(ac, bp);
    if(d3 >= 0 && d4 <= d3) { u = 1; goto done; }
    vc = d1 * d4 - d3 * d2; if(vc <= 0 && d1 >= 0 && d3 <= 0) { u = d1 / (d1 - d3); goto done; }
    cp = sub(p, c); d5 = dot(ab, cp); d6 = dot(ac, cp);
    if(d6 >= 0 && d5 <= d6) { v = 1; goto done; }
    vb = d5 * d2 - d1 * d6; if(vb <= 0 && d2 >= 0 && d6 <= 0) { v = d2 / (d2 - d6); goto done; }
    va = d3 * d6 - d5 * d4; if(va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { v = (d4 - d3) / ((d4 - d3) + (d5 - d6)); u = 1 - v; goto done; }
    { double s = va + vb + vc; if(s > 0) { u = vb / s; v = vc / s; } }
done:
    bc[0] = 1 - u - v; bc[1] = u; bc[2] = v; q = add(a, add(mul(ab, u), mul(ac, v)));
    return dot(sub(p, q), sub(p, q));
}
/* 表裏を取り違えないよう、向きが n と合う面だけを探す */
static int nearest(V p, V n, double bc[3], double *dist) {
    int cx = (int)floor((p.x - gmin.x) / CELL), cy = (int)floor((p.y - gmin.y) / CELL), cz = (int)floor((p.z - gmin.z) / CELL), r, best = -1, pass;
    double bd = 1e30;
    for(pass = 0; pass < 2 && best < 0; pass++) for(r = 0; r < 8; r++) {
        int x, y, z, i, k;
        if(best >= 0 && bd < (r - 1) * CELL * (r - 1) * CELL && r > 0) break;
        for(z = cz - r; z <= cz + r; z++) for(y = cy - r; y <= cy + r; y++) for(x = cx - r; x <= cx + r; x++) {
            if(abs(z - cz) != r && abs(y - cy) != r && abs(x - cx) != r) continue;
            if(x < 0 || y < 0 || z < 0 || x >= gx || y >= gy || z >= gz) continue;
            for(i = ghead[(z * gy + y) * gx + x]; i >= 0; i = gnext[i]) {
                double b[3], d; int f = gtri[i]; V nn = vec(0, 0, 0);
                d = closest(p, f, b); if(d >= bd) continue;
                for(k = 0; k < 3; k++) nn = add(nn, mul(hnrm(hi[f*3+k]), b[k]));
                if(!pass && dot(nn, n) < .3) continue;
                bd = d; best = f; memcpy(bc, b, sizeof(b));
            }
        }
    }
    *dist = sqrt(bd);
    return best;
}

/* ---- UV 展開 ---- */
#define PAD 2
typedef struct { int f0, n; double w, h; int x, y; double minu, minv; } Chart;
static int *fchart, *corder, nchart;
static double (*fuv)[3][2], *fscale;
static Chart *charts;
static V *fnorm;
static int S;                 /* テクスチャの一辺 */

static double orient(const double *a, const double *b, const double *c) { return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0]); }
static int overlap2d(double a[3][2], double b[3][2]) { /* 分離軸で調べる。どちらも反時計回り */
    int s, i, k;
    for(s = 0; s < 2; s++) { double (*p)[2] = s ? b : a, (*q)[2] = s ? a : b;
        for(i = 0; i < 3; i++) { int out = 1; double *e0 = p[i], *e1 = p[(i+1)%3], l = hypot(e1[0]-e0[0], e1[1]-e0[1]); for(k = 0; k < 3; k++) if(orient(e0, e1, q[k]) > 1e-5 * l) out = 0; if(out) return 0; } }
    return 1;
}
static void project(int f, V u, V v, double out[3][2]) { int k; for(k = 0; k < 3; k++) { out[k][0] = dot(mp[mt[f][k]], u); out[k][1] = dot(mp[mt[f][k]], v); } }

static void unwrap(void) {
    int (*adj)[3] = xalloc(mf * sizeof(*adj)), i, k, j, done = 0, *queue = xalloc(mf * 4 * sizeof(int)); double *fa = xalloc(mf * sizeof(double));
    fchart = xalloc(mf * sizeof(int)); corder = xalloc(mf * sizeof(int)); fuv = xalloc(mf * sizeof(*fuv)); charts = xalloc(mf * sizeof(Chart)); fnorm = xalloc(mf * sizeof(V)); fscale = xalloc(mf * sizeof(double));
    { List *l = xalloc(mv * sizeof(List));
      for(i = 0; i < mf; i++) for(k = 0; k < 3; k++) push(&l[mt[i][k]], i);
      for(i = 0; i < mf; i++) for(k = 0; k < 3; k++) { int a = mt[i][k], b = mt[i][(k+1)%3], m; adj[i][k] = -1;
          for(j = 0; j < l[a].n; j++) for(m = 0; m < 3; m++) if(l[a].d[j] != i && mt[l[a].d[j]][m] == b && mt[l[a].d[j]][(m+1)%3] == a) adj[i][k] = l[a].d[j]; }
      for(i = 0; i < mv; i++) free(l[i].d);
      free(l); }
    for(i = 0; i < mf; i++) { V n = cross(sub(mp[mt[i][1]], mp[mt[i][0]]), sub(mp[mt[i][2]], mp[mt[i][0]])); double hd = 0; fa[i] = len(n); fnorm[i] = norm(n); fchart[i] = -1;
        for(k = 0; k < 3; k++) hd += kindweight(mt[i][k], KIND_HEAD) / 3;
        fscale[i] = hd > .5 ? 2.0 : 1.0; } /* 顔は細かく */
    while(done < mf) {
        int seed = -1, qh = 0, qn = 0, c = nchart++, start = done; V avg, u, v; double sc;
        for(i = 0; i < mf; i++) if(fchart[i] < 0 && (seed < 0 || fa[i] > fa[seed])) seed = i;
        avg = fnorm[seed]; sc = fscale[seed];
        /* まわりの面で平均して、投影の向きを決める */
        for(j = 0; j < 3; j++) { V s = mul(fnorm[seed], fa[seed]); int h = 0; stamp = 0; queue[0] = seed; qn = 1;
            { static uint8_t *seen; if(!seen) seen = xalloc(mf); memset(seen, 0, mf); seen[seed] = 1;
              for(h = 0; h < qn; h++) for(k = 0; k < 3; k++) { int g = adj[queue[h]][k]; if(g < 0 || seen[g] || fchart[g] >= 0 || fscale[g] != sc || dot(fnorm[g], avg) < .72) continue; seen[g] = 1; s = add(s, mul(fnorm[g], fa[g])); queue[qn++] = g; } }
            s = norm(s); if(dot(s, fnorm[seed]) < .72) break; avg = s; }
        u = norm(cross(fabs(avg.y) < .9 ? vec(0, 1, 0) : vec(1, 0, 0), avg)); v = cross(avg, u);
        qn = 0; queue[qn++] = seed;
        while(qh < qn) {
            int f = queue[qh++], bad = 0; double p[3][2];
            if(fchart[f] >= 0) continue;
            project(f, u, v, p);
            for(i = start; i < done && !bad; i++) bad = overlap2d(p, fuv[corder[i]]);
            if(bad) continue;
            memcpy(fuv[f], p, sizeof(p)); fchart[f] = c; corder[done++] = f;
            for(k = 0; k < 3; k++) { int g = adj[f][k]; if(g >= 0 && fchart[g] < 0 && fscale[g] == sc && dot(fnorm[g], avg) > .5 && qn < mf * 4) queue[qn++] = g; }
        }
        need(done > start, "unwrap failed");
        { /* 面積が最小になる向きに回す */
            double bestA = 1e30, ba = 0; int a;
            for(a = 0; a < 45; a++) { double t = a * 2 * M_PI / 180, x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
                for(i = start; i < done; i++) for(k = 0; k < 3; k++) { double *q = fuv[corder[i]][k], x = q[0]*cos(t)-q[1]*sin(t), y = q[0]*sin(t)+q[1]*cos(t); x0 = fmin(x0, x); x1 = fmax(x1, x); y0 = fmin(y0, y); y1 = fmax(y1, y); }
                if((x1-x0)*(y1-y0) < bestA) { bestA = (x1-x0)*(y1-y0); ba = t; } }
            charts[c].minu = charts[c].minv = 1e9; charts[c].w = charts[c].h = -1e9;
            for(i = start; i < done; i++) for(k = 0; k < 3; k++) { double *q = fuv[corder[i]][k], x = (q[0]*cos(ba)-q[1]*sin(ba))*sc, y = (q[0]*sin(ba)+q[1]*cos(ba))*sc; q[0] = x; q[1] = y; charts[c].minu = fmin(charts[c].minu, x); charts[c].minv = fmin(charts[c].minv, y); charts[c].w = fmax(charts[c].w, x); charts[c].h = fmax(charts[c].h, y); }
            charts[c].w -= charts[c].minu; charts[c].h -= charts[c].minv; charts[c].f0 = start; charts[c].n = done - start;
        }
    }
    printf("  %d uv charts\n", nchart); free(adj); free(queue); free(fa);
}
static int cmpc(const void *a, const void *b) { double x = fmax(charts[*(int*)a].h, charts[*(int*)a].w), y = fmax(charts[*(int*)b].h, charts[*(int*)b].w); return x < y ? 1 : x > y ? -1 : 0; }
static int pack(double s) { /* 空いている一番低い所へ置いていく */
    static int *sky, *ord; int i, x, k;
    if(!sky) { sky = xalloc(S * sizeof(int)); ord = xalloc(nchart * sizeof(int)); for(i = 0; i < nchart; i++) ord[i] = i; qsort(ord, nchart, sizeof(int), cmpc); }
    memset(sky, 0, S * sizeof(int));
    for(i = 0; i < nchart; i++) {
        Chart *c = &charts[ord[i]]; int w = (int)ceil(c->w * s) + 1 + PAD * 2, h = (int)ceil(c->h * s) + 1 + PAD * 2, bx = -1, by = 1 << 30;
        if(w > S || h > S) return 0;
        for(x = 0; x + w <= S; x++) { int y = 0; for(k = 0; k < w; k++) if(sky[x+k] > y) { y = sky[x+k]; if(y >= by) break; } if(y < by) { by = y; bx = x; } }
        if(bx < 0 || by + h > S) return 0;
        c->x = bx; c->y = by; for(k = 0; k < w; k++) sky[bx+k] = by + h;
    }
    return 1;
}

static void sampletex(const uint8_t *t, double u, double v, double out[3]) {
    double x = u * tw - .5, y = v * th - .5; int x0 = (int)floor(x), y0 = (int)floor(y), i, j, k; double fx = x - x0, fy = y - y0;
    out[0] = out[1] = out[2] = 0;
    for(j = 0; j < 2; j++) for(i = 0; i < 2; i++) { int xx = x0 + i, yy = y0 + j; double w = (i ? fx : 1-fx) * (j ? fy : 1-fy); xx = xx < 0 ? 0 : xx >= tw ? tw-1 : xx; yy = yy < 0 ? 0 : yy >= th ? th-1 : yy; for(k = 0; k < 3; k++) out[k] += t[((size_t)yy * tw + xx) * 3 + k] * w; }
}

typedef struct { float p[3], n[3]; uint8_t bone[4], w[4], metal, gloss, pad[2]; } OutPos;
typedef struct { uint16_t pos, pad; float u, v; } OutWedge;

int main(int argc, char **argv) {
    FILE *f; int32_t h[8]; int i, k, x, y; uint8_t *img, *cov; V *ln; OutPos *op; double scale;
    need(argc == 4, "usage: reduce in.bin out.bin out.rgb");
    f = fopen(argv[1], "rb"); need(f != NULL, "cannot open input"); need(fread(h, 4, 8, f) == 8, "short input");
    hv = h[0]; hf = h[1]; tw = h[2]; th = h[3]; nbone = h[4]; target = h[5]; S = h[6];
    need(nbone <= MAXB, "too many bones");
#define RD(p, n) do { p = xalloc(n); need(fread(p, 1, (n), f) == (size_t)(n), "short input"); } while(0)
    need(fread(kind, 4, nbone, f) == (size_t)nbone, "short input");
    RD(hp, hv * 12); RD(hn, hv * 12); RD(huv, hv * 8); RD(hj, hv * 4); RD(hw, hv * 16); RD(hi, hf * 12);
    RD(base, (size_t)tw * th * 3); RD(orm, (size_t)tw * th * 3); fclose(f);

    printf("input : %d tris, %d vertices\n", hf, hv);
    simplify();
    { int n[4] = { 0 }; for(i = 0; i < mf; i++) { int b = 0; double bw = -1; for(k = 0; k < 4; k++) { double w = kindweight(mt[i][0], k); if(w > bw) { bw = w; b = k; } } n[b]++; }
      printf("output: %d tris, %d vertices (body %d, cape %d, head %d, hand %d)\n", mf, mv, n[0], n[1], n[2], n[3]); }

    /* 法線と金属らしさは元モデルから、ボーンの重みは縮約で混ぜたものから上位 3 本 */
    buildgrid();
    ln = xalloc(mv * sizeof(V)); op = xalloc(mv * sizeof(OutPos));
    for(i = 0; i < mf; i++) { V a = mp[mt[i][0]], n = cross(sub(mp[mt[i][1]], a), sub(mp[mt[i][2]], a)); for(k = 0; k < 3; k++) ln[mt[i][k]] = add(ln[mt[i][k]], n); }
    for(i = 0; i < mv; i++) {
        double bc[3], d, mr[3], t[3], sum = 0; int fc, b[4]; V n = norm(ln[i]), hn2 = vec(0, 0, 0); double us = 0, vs = 0;
        fc = nearest(mp[i], n, bc, &d);
        if(fc >= 0) {
            for(k = 0; k < 3; k++) { int v = hi[fc*3+k]; hn2 = add(hn2, mul(hnrm(v), bc[k])); us += huv[v*2] * bc[k]; vs += huv[v*2+1] * bc[k]; }
            sampletex(orm, us, vs, mr); op[i].gloss = (uint8_t)(255 - mr[1]); op[i].metal = (uint8_t)mr[2]; (void)t;
            if(dot(hn2, n) > 0) n = norm(add(mul(norm(hn2), .5), mul(n, .5)));
        }
        ln[i] = n; op[i].p[0] = (float)mp[i].x; op[i].p[1] = (float)mp[i].y; op[i].p[2] = (float)mp[i].z; op[i].n[0] = (float)n.x; op[i].n[1] = (float)n.y; op[i].n[2] = (float)n.z;
        for(k = 0; k < 4; k++) { int j; b[k] = 0; for(j = 1; j < nbone; j++) if(mw[i][j] > mw[i][b[k]]) b[k] = j; t[0] = mw[i][b[k]]; op[i].bone[k] = (uint8_t)b[k]; op[i].w[k] = (uint8_t)(t[0] * 255 + .5); sum += op[i].w[k]; mw[i][b[k]] = 0; if(k == 3 || t[0] < .08) op[i].w[k] = 0; /* 影響の小さいボーンは省く (最大 3 本) */ }
        sum = op[i].w[0] + op[i].w[1] + op[i].w[2] + op[i].w[3]; { int rest = 255; for(k = 1; k < 4; k++) { op[i].w[k] = (uint8_t)(op[i].w[k] * 255 / sum + .5); rest -= op[i].w[k]; } op[i].w[0] = (uint8_t)rest; }
    }

    unwrap();
    { double lo = 10, up = 5000; for(i = 0; i < 24; i++) { double m = (lo + up) / 2; if(pack(m)) lo = m; else up = m; } scale = lo; pack(scale); printf("  %.0f texels per meter\n", scale); }
    for(i = 0; i < mf; i++) { Chart *c = &charts[fchart[i]]; for(k = 0; k < 3; k++) { fuv[i][k][0] = (fuv[i][k][0] - c->minu) * scale + c->x + PAD + .5; fuv[i][k][1] = (fuv[i][k][1] - c->minv) * scale + c->y + PAD + .5; } }

    /* ベイク。1 テクセルを 3x3 点で調べて平均する */
    img = xalloc(S * S * 3); cov = xalloc(S * S);
    {
        double *acc = xalloc(S * S * 4 * sizeof(double)), worst = 0; long filled = 0;
        for(i = 0; i < mf; i++) {
            double (*q)[2] = fuv[i], A = orient(q[0], q[1], q[2]), x0 = 1e9, x1 = -1, y0 = 1e9, y1 = -1; int sx, sy;
            if(A <= 1e-9) continue;
            for(k = 0; k < 3; k++) { x0 = fmin(x0, q[k][0]); x1 = fmax(x1, q[k][0]); y0 = fmin(y0, q[k][1]); y1 = fmax(y1, q[k][1]); }
            for(y = (int)y0; y <= (int)y1 && y < S; y++) for(x = (int)x0; x <= (int)x1 && x < S; x++) for(sy = 0; sy < 3; sy++) for(sx = 0; sx < 3; sx++) {
                double pt[2] = { x + (sx + .5) / 3, y + (sy + .5) / 3 }, w[3], bc[3], d, us = 0, vs = 0, c[3], o[3], *a = &acc[(y * S + x) * 4], shade; V p = vec(0, 0, 0), n = p, hh = p; int fc;
                w[0] = orient(q[1], q[2], pt) / A; w[1] = orient(q[2], q[0], pt) / A; w[2] = 1 - w[0] - w[1];
                if(w[0] < 0 || w[1] < 0 || w[2] < 0) continue;
                for(k = 0; k < 3; k++) { p = add(p, mul(mp[mt[i][k]], w[k])); n = add(n, mul(ln[mt[i][k]], w[k])); }
                n = norm(n); fc = nearest(p, n, bc, &d); if(fc < 0) continue;
                worst = fmax(worst, d);
                for(k = 0; k < 3; k++) { int v = hi[fc*3+k]; us += huv[v*2] * bc[k]; vs += huv[v*2+1] * bc[k]; hh = add(hh, mul(hnrm(v), bc[k])); }
                sampletex(base, us, vs, c); sampletex(orm, us, vs, o); hh = norm(hh);
                /* 減らして消えた細かい凹凸を、陰影として色に残す */
                shade = (1.0 + .55 * (hh.y - n.y) + .25 * (dot(hh, n) - 1)) * (.55 + .45 * o[0] / 255); shade = shade < .4 ? .4 : shade > 1.35 ? 1.35 : shade;
                for(k = 0; k < 3; k++) a[k] += fmin(255, c[k] * shade);
                a[3] += 1;
            }
        }
        for(i = 0; i < S * S; i++) if(acc[i*4+3] > 0) { for(k = 0; k < 3; k++) img[i*3+k] = (uint8_t)(acc[i*4+k] / acc[i*4+3] + .5); cov[i] = 1; filled++; }
        printf("  atlas filled %.0f%%, max distance to the original %.1f mm\n", 100.0 * filled / S / S, worst * 1000);
        free(acc);
        for(k = 0; k < 200; k++) { /* 余白を隣の色で埋める (縮小したときに継ぎ目がにじまないように) */
            uint8_t *c2 = xalloc(S * S); memcpy(c2, cov, S * S);
            for(y = 0; y < S; y++) for(x = 0; x < S; x++) if(!cov[y*S+x]) { int s[3] = {0}, n = 0, dx, dy, c; for(dy = -1; dy < 2; dy++) for(dx = -1; dx < 2; dx++) { int xx = x+dx, yy = y+dy; if(xx < 0 || yy < 0 || xx >= S || yy >= S || !cov[yy*S+xx]) continue; for(c = 0; c < 3; c++) s[c] += img[(yy*S+xx)*3+c]; n++; } if(n) { for(c = 0; c < 3; c++) img[(y*S+x)*3+c] = (uint8_t)(s[c] / n); c2[y*S+x] = 1; } }
            memcpy(cov, c2, S * S); free(c2);
        }
    }

    { /* くさび (位置 + UV) とストリップ */
        OutWedge *w = xalloc(mf * 3 * sizeof(OutWedge)); int (*ft)[3] = xalloc(mf * sizeof(*ft)), nw = 0, ns = 0, strips = 0, left = mf, c; uint16_t *st = xalloc(mf * 3 * 2); uint8_t *used = xalloc(mf); int32_t o[4]; int *tmp = xalloc((mf + 2) * sizeof(int)), *bst = xalloc((mf + 2) * sizeof(int)), *tf = xalloc(mf * sizeof(int)), *bf = xalloc(mf * sizeof(int));
        for(c = 0; c < nchart; c++) { int w0 = nw, j; for(i = charts[c].f0; i < charts[c].f0 + charts[c].n; i++) { int fc = corder[i]; for(k = 0; k < 3; k++) { for(j = w0; j < nw; j++) if(w[j].pos == mt[fc][k]) break; if(j == nw) { w[nw].pos = (uint16_t)mt[fc][k]; w[nw].u = (float)(fuv[fc][k][0] / S); w[nw].v = (float)(fuv[fc][k][1] / S); nw++; } ft[fc][k] = j; } } }
        need(nw < 32768, "too many vertices");
        for(c = 0; c < nchart; c++) { int f0 = charts[c].f0, f1 = f0 + charts[c].n, rem = charts[c].n;
            while(rem) { int bn = 0, bfn = 0, s, r;
                for(s = f0; s < f1; s++) if(!used[corder[s]]) for(r = 0; r < 3; r++) { /* 一番長く続く始め方を選ぶ */
                    int n = 0, fn = 0, fc = corder[s], j;
                    tmp[n++] = ft[fc][r]; tmp[n++] = ft[fc][(r+1)%3]; tmp[n++] = ft[fc][(r+2)%3]; tf[fn++] = fc; used[fc] = 2;
                    for(;;) { int odd = n & 1, a = odd ? tmp[n-1] : tmp[n-2], b = odd ? tmp[n-2] : tmp[n-1], g = -1, third = 0; /* 次の三角形の向きは交互 */
                        for(j = f0; j < f1 && g < 0; j++) if(!used[corder[j]]) for(k = 0; k < 3; k++) if(ft[corder[j]][k] == a && ft[corder[j]][(k+1)%3] == b) { g = corder[j]; third = ft[g][(k+2)%3]; break; }
                        if(g < 0) break;
                        used[g] = 2; tf[fn++] = g; tmp[n++] = third; }
                    for(j = 0; j < fn; j++) used[tf[j]] = 0;
                    if(n > bn) { bn = n; bfn = fn; memcpy(bst, tmp, n * sizeof(int)); memcpy(bf, tf, fn * sizeof(int)); }
                }
                for(k = 0; k < bn; k++) st[ns++] = (uint16_t)(bst[k] | (k == bn - 1 ? 0x8000 : 0));
                for(k = 0; k < bfn; k++) used[bf[k]] = 1;
                rem -= bfn; left -= bfn; strips++; } }
        need(left == 0, "strip failed");
        printf("  %d wedges, %d strips, %d strip vertices\n", nw, strips, ns);
        f = fopen(argv[2], "wb"); need(f != NULL, "cannot write"); o[0] = mv; o[1] = nw; o[2] = ns; o[3] = mf;
        fwrite(o, 4, 4, f); fwrite(op, sizeof(OutPos), mv, f); fwrite(w, sizeof(OutWedge), nw, f); fwrite(st, 2, ns, f); fclose(f);
        f = fopen(argv[3], "wb"); need(f != NULL, "cannot write"); fwrite(img, 3, S * S, f); fclose(f);
    }
    return 0;
}
