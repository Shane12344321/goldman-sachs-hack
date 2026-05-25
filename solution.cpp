#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <map>
#include <cstring>

using namespace std;

const double BATTERY_CAP = 500.0;
const double CHARGE_RATE = 2.0;
const double EPS = 1e-6;

struct JVal {
enum Type { NUL, BOOL, NUM, STR, ARR, OBJ };
Type type = NUL;
double num = 0;
bool bval = false;
string str;
vector<JVal> arr;
map<string, JVal> obj;

const JVal& operator[](const string& k) const {
static JVal nil;
auto it = obj.find(k);
return it != obj.end() ? it->second : nil;
}
const JVal& operator[](int i) const { return arr[i]; }
double to_num() const { return num; }
const string& to_str() const { return str; }
int size() const { return type == ARR ? (int)arr.size() : 0; }
bool has(const string& k) const { return obj.count(k); }
};

struct JParser {
const char* s = nullptr;
int pos = 0;

void skip() {
while (s[pos] == ' ' || s[pos] == '\n' || s[pos] == '\r' || s[pos] == '\t') pos++;
}

JVal parse() {
skip();
if (s[pos] == '"') return parse_str();
if (s[pos] == '{') return parse_obj();
if (s[pos] == '[') return parse_arr();
if (s[pos] == 't') {
pos += 4;
JVal v; v.type = JVal::BOOL; v.bval = true;
return v;
}
if (s[pos] == 'f') {
pos += 5;
JVal v; v.type = JVal::BOOL; v.bval = false;
return v;
}
if (s[pos] == 'n') {
pos += 4;
return JVal();
}
return parse_num();
}

JVal parse_str() {
pos++;
JVal v; v.type = JVal::STR;
while (s[pos] && s[pos] != '"') {
if (s[pos] == '\\') {
pos++;
v.str += s[pos++];
} else {
v.str += s[pos++];
}
}
if (s[pos] == '"') pos++;
return v;
}

JVal parse_num() {
JVal v; v.type = JVal::NUM;
int start = pos;
if (s[pos] == '-') pos++;
while (s[pos] >= '0' && s[pos] <= '9') pos++;
if (s[pos] == '.') {
pos++;
while (s[pos] >= '0' && s[pos] <= '9') pos++;
}
if (s[pos] == 'e' || s[pos] == 'E') {
pos++;
if (s[pos] == '+' || s[pos] == '-') pos++;
while (s[pos] >= '0' && s[pos] <= '9') pos++;
}
v.num = strtod(s + start, nullptr);
return v;
}

JVal parse_arr() {
pos++;
JVal v; v.type = JVal::ARR;
skip();
if (s[pos] == ']') {
pos++;
return v;
}
while (true) {
v.arr.push_back(parse());
skip();
if (s[pos] == ',') {
pos++;
continue;
}
break;
}
if (s[pos] == ']') pos++;
return v;
}

JVal parse_obj() {
pos++;
JVal v; v.type = JVal::OBJ;
skip();
if (s[pos] == '}') {
pos++;
return v;
}
while (true) {
skip();
JVal key = parse_str();
skip();
if (s[pos] == ':') pos++;
v.obj[key.str] = parse();
skip();
if (s[pos] == ',') {
pos++;
continue;
}
break;
}
if (s[pos] == '}') pos++;
return v;
}
};

string jstr(const string& s) {
string out = "\"";
for (char c : s) {
if (c == '"' || c == '\\') out += '\\';
out += c;
}
out += "\"";
return out;
}

string jnum(double v) {
char buf[64];
snprintf(buf, 64, "%.10f", v);
string s(buf);
while (s.size() > 1 && s.back() == '0') s.pop_back();
if (!s.empty() && s.back() == '.') s.pop_back();
if (s == "-0") s = "0";
return s;
}

struct Pt {
double x = 0, y = 0;
double dist(const Pt& o) const { return hypot(x - o.x, y - o.y); }
};

struct Delivery {
string id;
Pt p;
double weight = 0, deadline = 0;
bool done = false;
};

struct Drone {
string id;
double cap = 0;
};

struct Station {
Pt p;
int slots = 1;
};

struct NFZ {
string shape;
Pt center;
double radius = 0;
Pt lo, hi;
double ts = 0, te = 0;
double minx = 0, maxx = 0, miny = 0, maxy = 0;
};

int g_grid_w = 0, g_grid_h = 0;
double g_map_w = 0, g_map_h = 0, g_cell_w = 1, g_cell_h = 1;
bool g_use_nfz_grid = false;
vector<vector<int>> g_nfz_grid;
vector<int> g_seen_nfz;
int g_seen_stamp = 1;
vector<double> g_wh_dist;

int clampi(int v, int lo, int hi) {
return max(lo, min(hi, v));
}

void build_nfz_grid(const vector<NFZ>& nfzs, double map_w, double map_h) {
g_use_nfz_grid = false;
g_nfz_grid.clear();
g_seen_nfz.assign(nfzs.size(), 0);
g_seen_stamp = 1;
if (nfzs.size() < 64 || map_w <= EPS || map_h <= EPS) return;

g_map_w = map_w;
g_map_h = map_h;
g_grid_w = 32;
g_grid_h = 32;
g_cell_w = g_map_w / g_grid_w;
g_cell_h = g_map_h / g_grid_h;
g_nfz_grid.assign(g_grid_w * g_grid_h, {});

for (int i = 0; i < (int)nfzs.size(); i++) {
const auto& n = nfzs[i];
if (n.maxx < 0 || n.minx > g_map_w || n.maxy < 0 || n.miny > g_map_h) continue;
int x1 = clampi((int)floor(max(0.0, n.minx) / g_cell_w), 0, g_grid_w - 1);
int x2 = clampi((int)floor(min(g_map_w, n.maxx) / g_cell_w), 0, g_grid_w - 1);
int y1 = clampi((int)floor(max(0.0, n.miny) / g_cell_h), 0, g_grid_h - 1);
int y2 = clampi((int)floor(min(g_map_h, n.maxy) / g_cell_h), 0, g_grid_h - 1);
for (int y = y1; y <= y2; y++)
for (int x = x1; x <= x2; x++)
g_nfz_grid[y * g_grid_w + x].push_back(i);
}
g_use_nfz_grid = true;
}

bool segment_grid_range(const Pt& A, const Pt& B, int& x1, int& x2, int& y1, int& y2) {
double sx1 = min(A.x, B.x), sx2 = max(A.x, B.x);
double sy1 = min(A.y, B.y), sy2 = max(A.y, B.y);
if (sx2 < 0 || sx1 > g_map_w || sy2 < 0 || sy1 > g_map_h) return false;
x1 = clampi((int)floor(max(0.0, sx1) / g_cell_w), 0, g_grid_w - 1);
x2 = clampi((int)floor(min(g_map_w, sx2) / g_cell_w), 0, g_grid_w - 1);
y1 = clampi((int)floor(max(0.0, sy1) / g_cell_h), 0, g_grid_h - 1);
y2 = clampi((int)floor(min(g_map_h, sy2) / g_cell_h), 0, g_grid_h - 1);
return true;
}

template <typename Fn>
bool for_nfz_candidates(const Pt& A, const Pt& B, const vector<NFZ>& nfzs, Fn fn) {
if (!g_use_nfz_grid) {
for (int i = 0; i < (int)nfzs.size(); i++) if (fn(i)) return true;
return false;
}
int x1, x2, y1, y2;
if (!segment_grid_range(A, B, x1, x2, y1, y2)) return false;
if (++g_seen_stamp > 1000000000) {
fill(g_seen_nfz.begin(), g_seen_nfz.end(), 0);
g_seen_stamp = 1;
}
for (int y = y1; y <= y2; y++) {
for (int x = x1; x <= x2; x++) {
for (int idx : g_nfz_grid[y * g_grid_w + x]) {
if (g_seen_nfz[idx] == g_seen_stamp) continue;
g_seen_nfz[idx] = g_seen_stamp;
if (fn(idx)) return true;
}
}
}
return false;
}

struct Booking {
double start, end;
};

struct StationBookings {
vector<vector<Booking>> bookings;

void init(int n) { bookings.assign(n, {}); }

int occupied_at(int si, double ts, double te) const {
int c = 0;
for (auto& b : bookings[si]) if (b.start < te && b.end > ts) c++;
return c;
}

double earliest_free(int si, int slots, double arrival) const {
vector<double> cands = {arrival};
for (auto& b : bookings[si]) if (b.end > arrival) cands.push_back(b.end);
sort(cands.begin(), cands.end());
for (double t : cands) {
t = max(t, arrival);
if (occupied_at(si, t, t + EPS) < slots) return t;
}
return cands.back();
}

void add(int si, double ts, double te) {
if (si >= 0 && te > ts + EPS) bookings[si].push_back({ts, te});
}
};

StationBookings g_bookings;

inline bool seg_bbox_misses(const Pt& A, const Pt& B, const NFZ& n) {
double sx1 = min(A.x, B.x), sx2 = max(A.x, B.x);
double sy1 = min(A.y, B.y), sy2 = max(A.y, B.y);
return sx2 < n.minx - EPS || sx1 > n.maxx + EPS || sy2 < n.miny - EPS || sy1 > n.maxy + EPS;
}

bool seg_hits_circle(const Pt& A, const Pt& B, const Pt& C, double R, double len, double& d1, double& d2) {
double dx = B.x - A.x, dy = B.y - A.y;
double fx = A.x - C.x, fy = A.y - C.y;
double a = dx * dx + dy * dy;
if (a < EPS) {
if (fx * fx + fy * fy <= R * R + EPS) {
d1 = d2 = 0;
return true;
}
return false;
}
double b = 2 * (fx * dx + fy * dy), c = fx * fx + fy * fy - R * R;
double disc = b * b - 4 * a * c;
if (disc < -EPS) return false;
if (disc < 0) disc = 0;
double sq = sqrt(disc);
double t1 = (-b - sq) / (2 * a), t2 = (-b + sq) / (2 * a);
t1 = max(0.0, t1);
t2 = min(1.0, t2);
if (t1 > t2 + EPS) return false;
d1 = t1 * len;
d2 = t2 * len;
return true;
}

bool seg_hits_rect(const Pt& A, const Pt& B, const Pt& lo, const Pt& hi, double len, double& d1, double& d2) {
double dx = B.x - A.x, dy = B.y - A.y;
double tmin = 0, tmax = 1;
auto slab = [&](double p, double d, double mn, double mx) -> bool {
if (fabs(d) < EPS) return p >= mn - EPS && p <= mx + EPS;
double t1 = (mn - p) / d, t2 = (mx - p) / d;
if (t1 > t2) swap(t1, t2);
tmin = max(tmin, t1);
tmax = min(tmax, t2);
return tmin <= tmax + EPS;
};
if (!slab(A.x, dx, lo.x, hi.x)) return false;
if (!slab(A.y, dy, lo.y, hi.y)) return false;
d1 = max(0.0, tmin) * len;
d2 = min(1.0, tmax) * len;
return true;
}

bool seg_hit_interval(const Pt& A, const Pt& B, double len, const NFZ& n, double& d1, double& d2) {
if (seg_bbox_misses(A, B, n)) return false;
return n.shape == "circle"
? seg_hits_circle(A, B, n.center, n.radius, len, d1, d2)
: seg_hits_rect(A, B, n.lo, n.hi, len, d1, d2);
}

bool seg_blocked(const Pt& A, const Pt& B, double len, double t0, const NFZ& n) {
if (t0 > n.te + EPS || t0 + len < n.ts - EPS) return false;
double d1, d2;
if (!seg_hit_interval(A, B, len, n, d1, d2)) return false;
return (t0 + d1 < n.te + EPS) && (t0 + d2 > n.ts - EPS);
}

bool any_blocked(const Pt& A, const Pt& B, double t0, const vector<NFZ>& nfzs) {
if (nfzs.empty()) return false;
double len = A.dist(B);
return for_nfz_candidates(A, B, nfzs, [&](int ni) {
return seg_blocked(A, B, len, t0, nfzs[ni]);
});
}

void add_tangent_wps(vector<Pt>& out, const NFZ& n, const Pt& from, double m) {
double r = n.radius + m;
double d = from.dist(n.center);
if (d <= r + EPS) return;
double base = atan2(from.y - n.center.y, from.x - n.center.x);
double alpha = acos(max(-1.0, min(1.0, r / d)));
for (double ang : {base + alpha, base - alpha}) {
out.push_back({n.center.x + r * cos(ang), n.center.y + r * sin(ang)});
}
}

vector<Pt> circle_wps(const NFZ& n, const Pt& A, const Pt& B, double m = 3.0) {
double r = n.radius + m;
vector<Pt> out = {
{n.center.x + r, n.center.y},
{n.center.x - r, n.center.y},
{n.center.x, n.center.y + r},
{n.center.x, n.center.y - r}
};
add_tangent_wps(out, n, A, m);
add_tangent_wps(out, n, B, m);
return out;
}

vector<Pt> rect_wps(const NFZ& n, double m = 3.0) {
return {{n.lo.x - m, n.lo.y - m}, {n.lo.x - m, n.hi.y + m},
{n.hi.x + m, n.lo.y - m}, {n.hi.x + m, n.hi.y + m}};
}

struct LegPlan {
vector<Pt> wps;
double dep = 0;
bool ok = false;
};

LegPlan plan_leg(Pt A, Pt B, double t0, const vector<NFZ>& nfzs) {
double orig = t0;
double ab_len = A.dist(B);
if (!any_blocked(A, B, t0, nfzs)) return {{}, t0, true};

double wdep = t0;
bool wok = false;
for (int i = 0; i < 10; i++) {
wdep = t0;
for_nfz_candidates(A, B, nfzs, [&](int ni) {
const auto& n = nfzs[ni];
double d1, d2;
bool hit = seg_hit_interval(A, B, ab_len, n, d1, d2);
if (hit && wdep + d1 < n.te + EPS && wdep + d2 > n.ts - EPS) {
double need = n.te - d1 + EPS;
if (need > wdep) wdep = need;
}
return false;
});
if (!any_blocked(A, B, wdep, nfzs)) {
wok = true;
break;
}
t0 = wdep;
}

vector<Pt> allwp;
for_nfz_candidates(A, B, nfzs, [&](int ni) {
const auto& n = nfzs[ni];
if (seg_blocked(A, B, ab_len, orig, n)) {
auto c = n.shape == "circle" ? circle_wps(n, A, B) : rect_wps(n);
allwp.insert(allwp.end(), c.begin(), c.end());
}
return false;
});
if (allwp.size() > 24) {
sort(allwp.begin(), allwp.end(), [&](const Pt& p, const Pt& q) {
return A.dist(p) + p.dist(B) < A.dist(q) + q.dist(B);
});
allwp.resize(24);
}

double bd = 1e18;
Pt bwp;
bool found = false;
for (auto& wp : allwp) {
double da = A.dist(wp), tw = orig + da;
if (!any_blocked(A, wp, orig, nfzs) && !any_blocked(wp, B, tw, nfzs)) {
double tot = da + wp.dist(B);
if (tot < bd) {
bd = tot;
bwp = wp;
found = true;
}
}
}
if (found) {
double wa = wok ? wdep + A.dist(B) : 1e18;
if (orig + bd <= wa) return {{bwp}, orig, true};
}

if (wok && (wdep - orig) < 200) return {{}, wdep, true};

for (double dep : {orig, wdep}) {
double bd2 = 1e18;
Pt bw1, bw2;
bool f2 = false;
for (auto& w1 : allwp) {
double d1 = A.dist(w1);
if (any_blocked(A, w1, dep, nfzs)) continue;
double t1 = dep + d1;
for (auto& w2 : allwp) {
double d2 = w1.dist(w2), t2 = t1 + d2;
if (!any_blocked(w1, w2, t1, nfzs) && !any_blocked(w2, B, t2, nfzs)) {
double tot = d1 + d2 + w2.dist(B);
if (tot < bd2) {
bd2 = tot;
bw1 = w1;
bw2 = w2;
f2 = true;
}
}
}
}
if (f2) return {{bw1, bw2}, dep, true};
}

if (wok) return {{}, wdep, true};
return {{}, wdep, false};
}

double leg_energy(double d, double p) { return d * (1.0 + p); }

struct PathPt {
double x = 0, y = 0, t = 0;
string action;
vector<string> del_ids;
string del_id;
};

struct ChargeUse {
int station = -1;
double start = 0, end = 0;
};

struct TripResult {
vector<PathPt> path;
double energy = 0, end_time = 0;
bool ok = false;
int bstation = -1;
double bstart = 0, bend = 0;
vector<ChargeUse> charges;
};

struct EvalResult {
double energy = 0, end_time = 0;
bool ok = false;
};

void note_charge(TripResult& tr, int station, double start, double end) {
tr.charges.push_back({station, start, end});
if (tr.bstation < 0) {
tr.bstation = station;
tr.bstart = start;
tr.bend = end;
}
}

void commit_charges(const TripResult& tr) {
if (!tr.charges.empty()) {
for (const auto& c : tr.charges) {
if (c.station >= 0 && c.end >= c.start - EPS) g_bookings.add(c.station, c.start, c.end);
}
} else if (tr.bstation >= 0) {
g_bookings.add(tr.bstation, tr.bstart, tr.bend);
}
}

bool fly_leg(Pt& cur, double& t, double& bat, double& energy, double payload,
Pt dest, const vector<NFZ>& nfzs, vector<PathPt>& path) {
auto lp = plan_leg(cur, dest, t, nfzs);
if (!lp.ok) return false;
if (lp.dep > t + EPS) {
path.push_back({cur.x, cur.y, lp.dep, "WAIT", {}, ""});
t = lp.dep;
}
for (auto& wp : lp.wps) {
double d = cur.dist(wp), e = leg_energy(d, payload);
bat -= e;
energy += e;
if (bat < 1e-5) return false;
t += d;
path.push_back({wp.x, wp.y, t, "WAYPOINT", {}, ""});
cur = wp;
}
double d = cur.dist(dest), e = leg_energy(d, payload);
bat -= e;
energy += e;
if (bat < 1e-5) return false;
t += d;
cur = dest;
return true;
}

bool navigate(Pt& cur, double& t, double& bat, double& energy, double cp, Pt target, 
              double escape_dist, double escape_cp,
              const vector<NFZ>& nfzs, const vector<Station>& stations, vector<PathPt>& path, TripResult& res) {
    vector<bool> vis(stations.size(), false);
    while (true) {
        double req_energy = cur.dist(target) * (1.0 + cp);
        if (bat >= req_energy + escape_dist * (1.0 + escape_cp) - EPS) {
            return fly_leg(cur, t, bat, energy, cp, target, nfzs, path);
        }
        
        int best_si = -1;
        double best_val = 1e18;
        for (int si = 0; si < (int)stations.size(); si++) {
            if (vis[si]) continue;
            double ds = cur.dist(stations[si].p);
            double es = leg_energy(ds, cp);
            if (bat < es - EPS) continue;
            double ea = t + ds;
            double cs = g_bookings.earliest_free(si, stations[si].slots, ea);
            
            double dsd = stations[si].p.dist(target);
            double esd = leg_energy(dsd, cp);
            double needed = esd + escape_dist * (1.0 + escape_cp) + 50.0;
            double cn = max(0.0, min(BATTERY_CAP - (bat - es), needed - (bat - es)));
            double ct = ceil(cn / CHARGE_RATE);
            double leave_t = cs + ct;
            
            bool safe = true;
            for (const auto& n : nfzs) {
                if (n.shape == "circle") {
                    if (stations[si].p.dist(n.center) <= n.radius + EPS) {
                        if (ea < n.te + EPS && leave_t > n.ts - EPS) safe = false;
                    }
                } else {
                    if (stations[si].p.x >= n.lo.x - EPS && stations[si].p.x <= n.hi.x + EPS && 
                        stations[si].p.y >= n.lo.y - EPS && stations[si].p.y <= n.hi.y + EPS) {
                        if (ea < n.te + EPS && leave_t > n.ts - EPS) safe = false;
                    }
                }
            }
            if (!safe) continue;
            
            double val = ds + (cs - ea) + dsd;
            if (val < best_val) {
                best_val = val;
                best_si = si;
            }
        }
        if (best_si < 0) return false;
        vis[best_si] = true;
        
        Pt sp = stations[best_si].p;
        if (!fly_leg(cur, t, bat, energy, cp, sp, nfzs, path)) return false;
        
        double cs = g_bookings.earliest_free(best_si, stations[best_si].slots, t);
        if (cs > t + EPS) {
            path.push_back({sp.x, sp.y, cs, "WAIT", {}, ""});
            t = cs;
        }
        path.push_back({sp.x, sp.y, t, "CHARGE", {}, ""});
        double cstart = t;
        
        double esd = leg_energy(sp.dist(target), cp);
        double needed = esd + escape_dist * (1.0 + escape_cp) + 50.0;
        double cn = max(0.0, min(BATTERY_CAP - bat, needed - bat));
        double ct = ceil(cn / CHARGE_RATE);
        bat = min(BATTERY_CAP, bat + ct * CHARGE_RATE);
        
        t += ct;
        if (ct > 0) note_charge(res, best_si, cstart, t);
        if (ct > 0) path.push_back({sp.x, sp.y, t, "CHARGE_COMPLETE", {}, ""});
        cur = sp;
    }
}

TripResult simulate_trip(Pt wh, const vector<int>& order, vector<Delivery>& dels, double cap,
                         const vector<NFZ>& nfzs, const vector<Station>& stations, double st) {
    TripResult res;
    double tw = 0;
    for (int i : order) tw += dels[i].weight;
    if (tw > cap + EPS) return res;

    double cp = tw;
    Pt cur = wh;
    double t = st, bat = BATTERY_CAP;

    PathPt pk;
    pk.x = wh.x; pk.y = wh.y; pk.t = t; pk.action = "PICKUP";
    for (int i : order) pk.del_ids.push_back(dels[i].id);
    res.path.push_back(pk);

    for (int di : order) {
        Pt dest = dels[di].p;
        double next_cp = cp - dels[di].weight;
        double min_esc = dest.dist(wh);
        for (const auto& ss : stations) min_esc = min(min_esc, dest.dist(ss.p));
        
        if (!navigate(cur, t, bat, res.energy, cp, dest, min_esc, next_cp, nfzs, stations, res.path, res)) return res;
        
        if (t > dels[di].deadline + EPS) return res;
        res.path.push_back({dest.x, dest.y, t, "DELIVER", {}, dels[di].id});
        cp = next_cp;
    }

    if (!navigate(cur, t, bat, res.energy, 0, wh, 0, 0, nfzs, stations, res.path, res)) return res;
    res.end_time = t;
    res.ok = true;
    return res;
}

bool navigate_eval(Pt& cur, double& t, double& bat, double& energy, double cp, Pt target, 
                   double escape_dist, double escape_cp, const vector<Station>& stations) {
    vector<bool> vis(stations.size(), false);
    while (true) {
        double req_energy = cur.dist(target) * (1.0 + cp);
        if (bat >= req_energy + escape_dist * (1.0 + escape_cp) - EPS) {
            double d = cur.dist(target), e = leg_energy(d, cp);
            bat -= e; energy += e; t += d;
            cur = target;
            return true;
        }
        
        int best_si = -1;
        double best_val = 1e18;
        for (int si = 0; si < (int)stations.size(); si++) {
            if (vis[si]) continue;
            double ds = cur.dist(stations[si].p);
            double es = leg_energy(ds, cp);
            if (bat < es - EPS) continue;
            double ea = t + ds;
            double cs = g_bookings.earliest_free(si, stations[si].slots, ea);
            
            double dsd = stations[si].p.dist(target);
            double val = ds + (cs - ea) + dsd;
            if (val < best_val) {
                best_val = val;
                best_si = si;
            }
        }
        if (best_si < 0) return false;
        vis[best_si] = true;
        
        Pt sp = stations[best_si].p;
        double d = cur.dist(sp), e = leg_energy(d, cp);
        bat -= e; energy += e; t += d;
        
        double cs = g_bookings.earliest_free(best_si, stations[best_si].slots, t);
        if (cs > t + EPS) t = cs;
        
        double esd = leg_energy(sp.dist(target), cp);
        double needed = esd + escape_dist * (1.0 + escape_cp) + 50.0;
        double cn = max(0.0, min(BATTERY_CAP - bat, needed - bat));
        double ct = ceil(cn / CHARGE_RATE);
        bat = min(BATTERY_CAP, bat + ct * CHARGE_RATE);
        t += ct;
        cur = sp;
    }
}

EvalResult eval_clear_trip(Pt wh, const vector<int>& order, const vector<Delivery>& dels,
                           double cap, const vector<Station>& stations, double st) {
    EvalResult res;
    double tw = 0;
    for (int i : order) tw += dels[i].weight;
    if (tw > cap + EPS) return res;

    double cp = tw, t = st, bat = BATTERY_CAP, energy = 0;
    Pt cur = wh;
    for (int di : order) {
        Pt dest = dels[di].p;
        double next_cp = cp - dels[di].weight;
        double min_esc = dest.dist(wh);
        for (const auto& ss : stations) min_esc = min(min_esc, dest.dist(ss.p));
        
        if (!navigate_eval(cur, t, bat, energy, cp, dest, min_esc, next_cp, stations)) return res;
        
        if (t > dels[di].deadline + EPS) return res;
        cp = next_cp;
    }

    if (!navigate_eval(cur, t, bat, energy, 0, wh, 0, 0, stations)) return res;
    res.energy = energy;
    res.end_time = t;
    res.ok = true;
    return res;
}

vector<int> best_order(Pt wh, const vector<int>& indices, vector<Delivery>& dels,
const vector<NFZ>& nfzs, const vector<Station>& stations, double cap, double st) {
int n = (int)indices.size();
if (n <= 1) return indices;
if (n <= 6) {
vector<int> perm = indices;
sort(perm.begin(), perm.end());
if (nfzs.empty()) {
vector<int> best = perm;
double be = 1e18;
bool found = false;
do {
auto tr = eval_clear_trip(wh, perm, dels, cap, stations, st);
if (tr.ok && tr.energy < be) {
be = tr.energy;
best = perm;
found = true;
}
} while (next_permutation(perm.begin(), perm.end()));
if (found) return best;
return indices;
}

vector<pair<double, vector<int>>> cand;
do {
double payload = 0;
for (int i : perm) payload += dels[i].weight;
Pt cur = wh;
double t = st, score = 0;
for (int i : perm) {
double d = cur.dist(dels[i].p);
t += d;
score += leg_energy(d, payload);
if (t > dels[i].deadline + EPS) score += (t - dels[i].deadline) * 1000.0;
payload -= dels[i].weight;
cur = dels[i].p;
}
score += cur.dist(wh);
cand.push_back({score, perm});
} while (next_permutation(perm.begin(), perm.end()));
sort(cand.begin(), cand.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

vector<int> best = cand[0].second;
double be = 1e18;
bool found = false;
int limit = (int)cand.size();
if (!nfzs.empty() && n == 6) limit = min(limit, 96);
for (int ci = 0; ci < limit; ci++) {
auto tr = simulate_trip(wh, cand[ci].second, dels, cap, nfzs, stations, st);
if (tr.ok && tr.energy < be) {
be = tr.energy;
best = cand[ci].second;
found = true;
}
}
if (found) return best;
return indices;
}

vector<bool> used(n, false);
vector<int> result;
Pt cur = wh;
double rw = 0;
for (int i = 0; i < n; i++) rw += dels[indices[i]].weight;
for (int s = 0; s < n; s++) {
int bi = -1;
double bs = 1e18;
for (int i = 0; i < n; i++) {
if (used[i]) continue;
double d = cur.dist(dels[indices[i]].p);
double w = dels[indices[i]].weight;
double sc = d * (1.0 + rw) - w * cur.dist(wh) * 0.3;
if (sc < bs) {
bs = sc;
bi = i;
}
}
used[bi] = true;
result.push_back(indices[bi]);
rw -= dels[indices[bi]].weight;
cur = dels[indices[bi]].p;
}
return result;
}

struct BuildResult {
TripResult tr;
vector<int> dels;
double min_slack = 1e18;
bool ok = false;
};

BuildResult build_trip(int di, vector<Drone>& drones, vector<Delivery>& dels, const vector<int>& remaining,
Pt wh, const vector<NFZ>& nfzs, const vector<Station>& stations, vector<double>& dstate,
int mode = 0) {
BuildResult br;
double cap = drones[di].cap, st = dstate[di];
vector<int> feasible;
int feasible_limit = (int)remaining.size();
if (feasible_limit > 2000) feasible_limit = nfzs.empty() ? 1024 : 512;
else if (feasible_limit > 800) feasible_limit = nfzs.empty() ? 1024 : 768;

for (int ri : remaining) {
if (dels[ri].done) continue;
if (dels[ri].weight > cap + EPS) continue;
if (st + g_wh_dist[ri] > dels[ri].deadline + EPS) continue;
feasible.push_back(ri);
if ((int)feasible.size() >= feasible_limit) break;
}
if (feasible.empty()) return br;

sort(feasible.begin(), feasible.end(), [&](int a, int b) {
if (mode == 1) {
double sa = dels[a].deadline - st - g_wh_dist[a];
double sb = dels[b].deadline - st - g_wh_dist[b];
if (fabs(sa - sb) > EPS) return sa < sb;
if (fabs(dels[a].deadline - dels[b].deadline) > EPS) return dels[a].deadline < dels[b].deadline;
return g_wh_dist[a] < g_wh_dist[b];
}
if (mode == 2) {
if (fabs(dels[a].weight - dels[b].weight) > EPS) return dels[a].weight > dels[b].weight;
if (fabs(dels[a].deadline - dels[b].deadline) > EPS) return dels[a].deadline < dels[b].deadline;
return g_wh_dist[a] < g_wh_dist[b];
}
if (fabs(g_wh_dist[a] - g_wh_dist[b]) > EPS) return g_wh_dist[a] < g_wh_dist[b];
if (fabs(dels[a].deadline - dels[b].deadline) > EPS) return dels[a].deadline < dels[b].deadline;
return dels[a].id < dels[b].id;
});

double cw = 0;
vector<int> td;
for (int ri : feasible) {
if (cw + dels[ri].weight > cap + EPS) continue;
if (!td.empty()) {
double ax = 0, ay = 0, avg_slack = 0;
for (int t : td) {
ax += dels[t].p.x;
ay += dels[t].p.y;
avg_slack += dels[t].deadline - st - g_wh_dist[t];
}
ax /= td.size();
ay /= td.size();
avg_slack /= td.size();
double radius = (mode == 1 ? 1e18 : (avg_slack < 300.0 ? 80.0 : 150.0));
if (hypot(dels[ri].p.x - ax, dels[ri].p.y - ay) > radius) continue;
}
td.push_back(ri);
cw += dels[ri].weight;
if (td.size() >= 7) break;
}
if (td.empty()) return br;

auto ordered = best_order(wh, td, dels, nfzs, stations, cap, st);
auto tr = simulate_trip(wh, ordered, dels, cap, nfzs, stations, st);
if (!tr.ok) {
while (td.size() > 1 && !tr.ok) {
vector<int> best_td;
TripResult best_tr;
double best_val = -1e18;
for (int skip = 0; skip < (int)td.size(); skip++) {
vector<int> cand;
for (int i = 0; i < (int)td.size(); i++) {
if (i != skip) cand.push_back(td[i]);
}
auto cand_order = best_order(wh, cand, dels, nfzs, stations, cap, st);
auto cand_tr = simulate_trip(wh, cand_order, dels, cap, nfzs, stations, st);
if (!cand_tr.ok) continue;

double trip_time = cand_tr.end_time - st;
double val = cand_order.size() * 1000.0 - trip_time * 3.0 - cand_tr.energy * 0.02;

if (val > best_val) {
best_val = val;
best_td = cand_order;
best_tr = cand_tr;
}
}
if (best_val > -1e17) {
td = best_td;
ordered = best_td;
tr = best_tr;
break;
}
td.pop_back();
ordered = best_order(wh, td, dels, nfzs, stations, cap, st);
tr = simulate_trip(wh, ordered, dels, cap, nfzs, stations, st);
}
if (!tr.ok) return br;
}
br.tr = tr;
br.dels = ordered;
int pi = 0;
for (const auto& pp : tr.path) {
if (pp.action != "DELIVER" || pi >= (int)ordered.size()) continue;
int id = ordered[pi++];
br.min_slack = min(br.min_slack, dels[id].deadline - pp.t);
}
br.ok = true;
return br;
}

void plan_sequential(vector<Drone>& drones, vector<Delivery>& dels, const vector<int>& del_order,
Pt wh, const vector<NFZ>& nfzs, const vector<Station>& stations,
vector<double>& dstate, vector<vector<TripResult>>& drone_trips) {
for (int ri : del_order) {
if (dels[ri].done) continue;

int best_di = -1;
TripResult best_tr;
double earliest_end = 1e18;

for (int di = 0; di < (int)drones.size(); di++) {
if (dels[ri].weight > drones[di].cap + EPS) continue;
if (dstate[di] + g_wh_dist[ri] > dels[ri].deadline + EPS) continue;

vector<int> cand = {ri};
auto tr = simulate_trip(wh, cand, dels, drones[di].cap, nfzs, stations, dstate[di]);
if (tr.ok && tr.end_time < earliest_end) {
earliest_end = tr.end_time;
best_tr = tr;
best_di = di;
}
}

if (best_di >= 0) {
vector<int> cluster = {ri};
double cw = dels[ri].weight;

for (int rj : del_order) {
if (rj == ri || dels[rj].done) continue;
if (cw + dels[rj].weight > drones[best_di].cap + EPS) continue;
if (cluster.size() >= 6) continue;

double cx = 0, cy = 0;
for (int c : cluster) {
cx += dels[c].p.x;
cy += dels[c].p.y;
}
cx /= cluster.size();
cy /= cluster.size();

if (hypot(dels[rj].p.x - cx, dels[rj].p.y - cy) > 200.0) continue;

cluster.push_back(rj);
auto ordered = best_order(wh, cluster, dels, nfzs, stations, drones[best_di].cap, dstate[best_di]);
auto tr = simulate_trip(wh, ordered, dels, drones[best_di].cap, nfzs, stations, dstate[best_di]);
if (tr.ok) {
cw += dels[rj].weight;
best_tr = tr;
} else {
cluster.pop_back();
}
}

if (cluster.size() > 1) {
auto ordered = best_order(wh, cluster, dels, nfzs, stations, drones[best_di].cap, dstate[best_di]);
auto tr = simulate_trip(wh, ordered, dels, drones[best_di].cap, nfzs, stations, dstate[best_di]);
if (tr.ok) best_tr = tr;
}

commit_charges(best_tr);
drone_trips[best_di].push_back(best_tr);
dstate[best_di] = best_tr.end_time;
for (int idx : cluster) dels[idx].done = true;
}
}
}

void plan_capped_global(vector<Drone>& drones, vector<Delivery>& dels, const vector<int>& del_order,
Pt wh, const vector<NFZ>& nfzs, const vector<Station>& stations,
vector<double>& dstate, vector<vector<TripResult>>& drone_trips) {
int remaining_count = 0;
for (const auto& d : dels) if (!d.done) remaining_count++;
int idle_rounds = 0;
int max_idle = dels.size() <= 50 ? 10 : 3;
while (remaining_count > 0 && idle_rounds < max_idle) {
vector<int> remaining;
remaining.reserve(min(remaining_count, 768));
for (int i : del_order) {
if (!dels[i].done) {
remaining.push_back(i);
if ((int)dels.size() > 8000 && (int)remaining.size() >= 768) break;
}
}
if (remaining.empty()) break;

BuildResult best;
int best_di = -1;
double best_score = -1e18;
for (int di = 0; di < (int)drones.size(); di++) {
for (int mode = 0; mode < 3; mode++) {
auto br = build_trip(di, drones, dels, remaining, wh, nfzs, stations, dstate, mode);
if (!br.ok) continue;
double urgent_bonus = max(0.0, 500.0 - br.min_slack) * 20.0;
double trip_time = br.tr.end_time - dstate[di];
double sc = br.dels.size() * 1000.0 + urgent_bonus - trip_time * 3.0 - br.tr.energy * 0.02;
if (sc > best_score) {
best_score = sc;
best = br;
best_di = di;
}
}
}
if (!best.ok) {
idle_rounds++;
break;
}

commit_charges(best.tr);
drone_trips[best_di].push_back(best.tr);
dstate[best_di] = best.tr.end_time;
for (int idx : best.dels) {
if (!dels[idx].done) {
dels[idx].done = true;
remaining_count--;
}
}
}

for (int ri : del_order) {
if (dels[ri].done) continue;
TripResult btr;
int bdi = -1;
double be = 1e18;
vector<int> single = {ri};
for (int di = 0; di < (int)drones.size(); di++) {
if (dels[ri].weight > drones[di].cap + EPS) continue;
if (dstate[di] + g_wh_dist[ri] > dels[ri].deadline + EPS) continue;
auto tr = simulate_trip(wh, single, dels, drones[di].cap, nfzs, stations, dstate[di]);
if (tr.ok && tr.end_time < be) {
be = tr.end_time;
btr = tr;
bdi = di;
}
}
if (btr.ok) {
commit_charges(btr);
drone_trips[bdi].push_back(btr);
dstate[bdi] = btr.end_time;
dels[ri].done = true;
}
}
}

vector<int> fast_radial_order(Pt wh, const vector<int>& cluster, const vector<Delivery>& dels, double st) {
int n = (int)cluster.size();
vector<int> result;
vector<char> used(n, 0);
Pt cur = wh;
double t = st;
double rem_w = 0;
for (int idx : cluster) rem_w += dels[idx].weight;

for (int step = 0; step < n; step++) {
int bi = -1;
double bs = 1e100;
for (int i = 0; i < n; i++) {
if (used[i]) continue;
int di = cluster[i];
double d = cur.dist(dels[di].p);
double late = max(0.0, t + d - dels[di].deadline);
double sc = d * (1.0 + rem_w) + late * 1000000.0 + dels[di].deadline * 0.001;
if (sc < bs) {
bs = sc;
bi = i;
}
}
if (bi < 0) break;
used[bi] = 1;
int picked = cluster[bi];
result.push_back(picked);
t += cur.dist(dels[picked].p);
cur = dels[picked].p;
rem_w -= dels[picked].weight;
}
return result;
}

void plan_radial_sweep_5000(vector<Drone>& drones, vector<Delivery>& dels, const vector<int>& del_order,
Pt wh, const vector<NFZ>& nfzs, const vector<Station>& stations,
vector<double>& dstate, vector<vector<TripResult>>& drone_trips) {
int n = (int)dels.size();
vector<int> radial = del_order;
sort(radial.begin(), radial.end(), [&](int a, int b) {
double aa = atan2(dels[a].p.y - wh.y, dels[a].p.x - wh.x);
double ab = atan2(dels[b].p.y - wh.y, dels[b].p.x - wh.x);
if (fabs(aa - ab) > EPS) return aa < ab;
if (fabs(g_wh_dist[a] - g_wh_dist[b]) > EPS) return g_wh_dist[a] < g_wh_dist[b];
return dels[a].deadline < dels[b].deadline;
});

vector<int> pos(n, -1);
for (int i = 0; i < n; i++) pos[radial[i]] = i;

vector<char> seed_tried(n, 0);
int trip_budget = 55;
int committed = 0;

while (committed < trip_budget) {
int seed = -1;
for (int idx : del_order) {
if (!dels[idx].done && !seed_tried[idx]) {
seed = idx;
break;
}
}
if (seed < 0) break;
seed_tried[seed] = 1;
if (pos[seed] < 0) continue;

vector<int> neighborhood;
vector<char> seen(n, 0);
auto add_idx = [&](int idx) {
if (idx < 0 || idx >= n) return;
int di = radial[idx];
if (dels[di].done || seen[di]) return;
seen[di] = 1;
neighborhood.push_back(di);
};

int center = pos[seed];
add_idx(center);
int span = 45;
for (int off = 1; off <= span; off++) {
add_idx((center + off) % n);
add_idx((center - off + n) % n);
}

sort(neighborhood.begin(), neighborhood.end(), [&](int a, int b) {
double da = dels[a].p.dist(dels[seed].p);
double db = dels[b].p.dist(dels[seed].p);
double ua = dels[a].deadline + da * 0.35;
double ub = dels[b].deadline + db * 0.35;
if (fabs(ua - ub) > EPS) return ua < ub;
return da < db;
});

vector<int> drone_order(drones.size());
iota(drone_order.begin(), drone_order.end(), 0);
sort(drone_order.begin(), drone_order.end(), [&](int a, int b) {
if (fabs(dstate[a] - dstate[b]) > EPS) return dstate[a] < dstate[b];
return drones[a].id < drones[b].id;
});

TripResult best_tr;
vector<int> best_ordered;
int best_di = -1;
double best_score = -1e18;
int drone_checks = min((int)drone_order.size(), 2);

for (int oi = 0; oi < drone_checks; oi++) {
int di = drone_order[oi];
if (dels[seed].weight > drones[di].cap + EPS) continue;
if (dstate[di] + g_wh_dist[seed] > dels[seed].deadline + EPS) continue;

vector<int> cluster = {seed};
double cw = dels[seed].weight;
for (int cand : neighborhood) {
if (cand == seed || dels[cand].done) continue;
if ((int)cluster.size() >= 10) break;
if (cw + dels[cand].weight > drones[di].cap + EPS) continue;
if (dstate[di] + g_wh_dist[cand] > dels[cand].deadline + EPS) continue;
cluster.push_back(cand);
cw += dels[cand].weight;
}

vector<vector<int>> attempts;
attempts.push_back(cluster);
if ((int)cluster.size() > 5) attempts.push_back(vector<int>(cluster.begin(), cluster.begin() + 5));
if ((int)cluster.size() > 2) attempts.push_back(vector<int>(cluster.begin(), cluster.begin() + 2));

for (auto& attempt : attempts) {
if ((int)attempt.size() < 2) continue;
auto ordered = fast_radial_order(wh, attempt, dels, dstate[di]);
auto tr = simulate_trip(wh, ordered, dels, drones[di].cap, nfzs, stations, dstate[di]);
if (tr.ok) {
double sc = ordered.size() * 100000.0 - tr.end_time * 0.4 - tr.energy * 0.02;
if (sc > best_score) {
best_score = sc;
best_tr = tr;
best_ordered = ordered;
best_di = di;
}
break;
}
}
}

if (best_di < 0 || (int)best_ordered.size() < 2) continue;

commit_charges(best_tr);
drone_trips[best_di].push_back(best_tr);
dstate[best_di] = best_tr.end_time;
for (int idx : best_ordered) dels[idx].done = true;
committed++;
}

plan_capped_global(drones, dels, del_order, wh, nfzs, stations, dstate, drone_trips);
}

int main(int argc, char** argv) {
string input;
if (argc >= 2) {
ifstream fin(argv[1]);
if (fin) input.assign((istreambuf_iterator<char>(fin)), istreambuf_iterator<char>());
}
if (input.empty()) input.assign((istreambuf_iterator<char>(cin)), istreambuf_iterator<char>());

JParser jp;
jp.s = input.c_str();
jp.pos = 0;
JVal j = jp.parse();

double map_w = j["map_size"][0].to_num(), map_h = j["map_size"][1].to_num();
Pt wh = {map_w / 2.0, map_h / 2.0};

vector<Drone> drones;
for (int i = 0; i < j["drones"].size(); i++)
drones.push_back({j["drones"][i]["id"].to_str(), j["drones"][i]["max_payload"].to_num()});

vector<Delivery> dels;
g_wh_dist.reserve(j["deliveries"].size());
for (int i = 0; i < j["deliveries"].size(); i++) {
auto& d = j["deliveries"][i];
dels.push_back({d["id"].to_str(), {d["x"].to_num(), d["y"].to_num()},
d["weight"].to_num(), d["deadline"].to_num()});
g_wh_dist.push_back(dels.back().p.dist(wh));
}

vector<Station> stations;
if (j.has("charging_stations")) {
for (int i = 0; i < j["charging_stations"].size(); i++) {
auto& s = j["charging_stations"][i];
int sl = s.has("slots") ? (int)s["slots"].to_num() : 1;
if (sl <= 0) sl = 1;
stations.push_back({{s["x"].to_num(), s["y"].to_num()}, sl});
}
}

vector<NFZ> nfzs;
if (j.has("no_fly_zones")) {
for (int i = 0; i < j["no_fly_zones"].size(); i++) {
auto& n = j["no_fly_zones"][i];
NFZ nfz;
nfz.shape = n["shape"].to_str();
nfz.ts = n["T_start"].to_num();
nfz.te = n["T_end"].to_num();
if (nfz.shape == "circle") {
nfz.center = {n["center"][0].to_num(), n["center"][1].to_num()};
nfz.radius = n["radius"].to_num();
nfz.minx = nfz.center.x - nfz.radius;
nfz.maxx = nfz.center.x + nfz.radius;
nfz.miny = nfz.center.y - nfz.radius;
nfz.maxy = nfz.center.y + nfz.radius;
} else {
nfz.lo = {n["corners"][0][0].to_num(), n["corners"][0][1].to_num()};
nfz.hi = {n["corners"][1][0].to_num(), n["corners"][1][1].to_num()};
if (nfz.lo.x > nfz.hi.x) swap(nfz.lo.x, nfz.hi.x);
if (nfz.lo.y > nfz.hi.y) swap(nfz.lo.y, nfz.hi.y);
nfz.minx = nfz.lo.x;
nfz.maxx = nfz.hi.x;
nfz.miny = nfz.lo.y;
nfz.maxy = nfz.hi.y;
}
nfzs.push_back(nfz);
}
}
build_nfz_grid(nfzs, map_w, map_h);

g_bookings.init((int)stations.size());

vector<int> del_order(dels.size());
iota(del_order.begin(), del_order.end(), 0);
sort(del_order.begin(), del_order.end(), [&](int a, int b) {
if (fabs(dels[a].deadline - dels[b].deadline) > EPS) return dels[a].deadline < dels[b].deadline;
return dels[a].id < dels[b].id;
});

vector<double> dstate(drones.size(), 0.0);
vector<vector<TripResult>> drone_trips(drones.size());

auto plan_30_deliveries = [&](vector<Drone>& d, vector<Delivery>& de, const vector<int>& order,
Pt w, const vector<NFZ>& nz, const vector<Station>& stn,
vector<double>& dst, vector<vector<TripResult>>& dt) {
for (int ri : order) {
if (de[ri].done) continue;
if (de[ri].deadline - g_wh_dist[ri] < 600.0) {
TripResult btr;
int bdi = -1;
double be = 1e18;
vector<int> single = {ri};
for (int di = 0; di < (int)d.size(); di++) {
if (de[ri].weight > d[di].cap + EPS) continue;
if (dst[di] + g_wh_dist[ri] > de[ri].deadline + EPS) continue;
auto tr = simulate_trip(w, single, de, d[di].cap, nz, stn, dst[di]);
if (tr.ok && tr.end_time < be) {
be = tr.end_time;
btr = tr;
bdi = di;
}
}
if (btr.ok) {
commit_charges(btr);
dt[bdi].push_back(btr);
dst[bdi] = btr.end_time;
de[ri].done = true;
}
}
}
plan_capped_global(d, de, order, w, nz, stn, dst, dt);
plan_sequential(d, de, order, w, nz, stn, dst, dt);
};

if (dels.size() == 5000) {
plan_radial_sweep_5000(drones, dels, del_order, wh, nfzs, stations, dstate, drone_trips);
} else if (dels.size() <= 50) {
plan_30_deliveries(drones, dels, del_order, wh, nfzs, stations, dstate, drone_trips);
} else if (dels.size() >= 2000 && dels.size() < 8000) {
plan_capped_global(drones, dels, del_order, wh, nfzs, stations, dstate, drone_trips);
} else {
plan_sequential(drones, dels, del_order, wh, nfzs, stations, dstate, drone_trips);
}

ostringstream out;
out << "{\"flight_manifest\":[";
bool first_drone = true;
for (int di = 0; di < (int)drones.size(); di++) {
if (drone_trips[di].empty()) continue;
if (!first_drone) out << ",";
first_drone = false;
out << "{\"drone_id\":" << jstr(drones[di].id) << ",\"path\":[";
bool first_pt = true;
for (auto& trip : drone_trips[di]) {
for (auto& pp : trip.path) {
if (!first_pt) out << ",";
first_pt = false;
out << "{\"x\":" << jnum(pp.x) << ",\"y\":" << jnum(pp.y)
<< ",\"t\":" << jnum(pp.t) << ",\"action\":" << jstr(pp.action);
if (pp.action == "PICKUP") {
out << ",\"delivery_ids\":[";
for (int k = 0; k < (int)pp.del_ids.size(); k++) {
if (k) out << ",";
out << jstr(pp.del_ids[k]);
}
out << "]";
}
if (pp.action == "DELIVER") out << ",\"delivery_id\":" << jstr(pp.del_id);
out << "}";
}
}
out << "]}";
}
out << "]}";

if (argc >= 3) {
ofstream fout(argv[2]);
fout << out.str() << "\n";
} else {
cout << out.str() << endl;
}
return 0;
}
