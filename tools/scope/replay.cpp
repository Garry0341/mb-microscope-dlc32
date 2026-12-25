// Host-side replay of the exact ScopeIS segment, parser and ISR arithmetic.
#include "../../FluidNC/extras/Scope/ScopeShaper.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
using namespace ScopeIS;

static Profile profileUnderTest;
static Filter filter;
static double carry;
static int actual[3];
static bool recording;
static std::vector<signed char> trace;
static void sample(const Segment* s) {
    unsigned bits = filter.tick(profileUnderTest, s);
    for (int i = 0; i < 3; ++i) {
        int delta = bits & (1 << i) ? (filter.dir & (1 << i) ? -1 : 1) : 0;
        actual[i] += delta;
        if (recording) trace.push_back(static_cast<signed char>(delta));
    }
}
static void drain() {
    while (filter.pending) sample(nullptr);
}
static void segment(const uint32_t* steps, int dir, unsigned events, double a, double b, double dt) {
    Segment s;
    s.prepare(dt, a, b, events, steps, dir, carry);
    do { sample(&s); } while (filter.left);
}
static void check() {
    Profile p {};
    for (const char* invalid : {"","V1,", "V1,0,0", "V1,6,1", "V1,2,0,1,2048,32767,1,0,32768",
         "V1,2,0,1,1,32766,1,0,32768", "V1,2,0,1,1,32767,1,0,32768x", "V1,1,0,32768,1,0,32768",
         "V1,2,0,32767,2047,1,2,0,1,2047,32767", "V1,2,0,1,0,32767,1,0,32768"})
        assert(!parse(invalid, p));
    std::mt19937 rng(151);
    int expected[3] {};
    for (int move = 0; move < 2000; ++move) {
        uint32_t steps[3] = {uint32_t(rng()%601), uint32_t(rng()%601), uint32_t(rng()%30)};
        if (move < 8) { steps[0]=1; steps[1]=0; steps[2]=1; }
        unsigned n = 0, dir = rng() % 8;
        for (int i=0; i<3; ++i) {
            if (steps[i] > n) n = steps[i];
            expected[i] += (dir & (1 << i)) ? -int(steps[i]) : int(steps[i]);
        }
        double a = n;
        while (a > 0) {
            double b = a - (1 + rng()%5000) / 100.;
            if (b < 0) b = 0;
            segment(steps, dir, n, a, b, (a-b) / (1000 + rng()%24001));
            if (!(rng()%47)) drain(); // hold and resume partway through a block
            a = b;
        }
        if (move%11 == 0 || move == 1999) {
            drain();
            for (int i=0; i<3; ++i) {
                assert(expected[i] == actual[i]);
                assert(filter.phase[i] == 0);
            }
        }
    }
    const uint32_t test[] = {40,25,0};
    segment(test, 0, 40, 40, 0, .004);
    assert(filter.pending);
    filter.clear(); // reset instead of draining
    for (int i=0; i<3; ++i) actual[i] = 0;
    segment(test, 3, 40, 40, 0, .004);
    drain();
    assert(actual[0]==-40 && actual[1]==-25 && actual[2]==0);
    filter.clear();
    carry = 0;
}
int main(int argc, char** argv) {
    if (argc != 3 || !parse(argv[1], profileUnderTest)) return 2;
    check();
    recording = true;
    uint32_t steps[3], dir, n;
    double a,b,dt;
    FILE* output = fopen(argv[2], "wb");
    if (!output) return 3;
    while (scanf("%u%u%u%u%u%lf%lf%lf", steps, steps+1, steps+2, &dir, &n, &a, &b, &dt)==8) {
        if (n) {
            segment(steps, dir, n, a, b, dt);
        } else {
            drain();
            uint32_t count = uint32_t(trace.size() / 3);
            if (fwrite(&count, 4, 1, output)!=1 || fwrite(trace.data(),1,trace.size(),output)!=trace.size()) return 4;
            trace.clear();
            filter.clear();
            carry = 0;
        }
    }
    return fclose(output);
}
