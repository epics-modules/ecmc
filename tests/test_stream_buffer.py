import os
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]

class StreamBufferTest(unittest.TestCase):
    def test_ownership_overflow_and_reset(self):
        source = r"""
#include "ecmcStreamBuffer.h"
#include <cassert>
int main() {
    ecmcStreamBuffer<4,2> q;
    assert(!q.configure(0,2));
    assert(!q.configure(2,5));
    assert(q.configure(2,2));
    auto tick=[&](unsigned n) {
        assert(q.sample(n,[&](unsigned c,double &v) noexcept {
            v=n+100*c; return true;
        }));
    };
    tick(0); assert(!q.acquire()); tick(1);
    auto a=q.acquire(); assert(a && a->sequence==0 && a->data[1][1]==101);
    for(unsigned i=2;i<8;++i) tick(i);
    assert(a->data[0][0]==0 && !q.acquire());
    q.release();
    tick(8); tick(9);
    auto b=q.acquire(); assert(b && b->sequence==1); q.release();
    auto c=q.acquire(); assert(c && c->sequence==2); q.release();
    auto d=q.acquire(); assert(d && d->sequence==4 && d->dropped==1 &&
        d->firstCycle==8 && d->data[1][1]==109); q.release();
    assert(!q.acquire());
    assert(q.configure(1,1)); tick(20);
    auto e=q.acquire(); assert(e && e->sequence==0 && e->firstCycle==20);
    q.release();
    assert(q.configure(1,2));
    tick(21);
    assert(!q.sample(22,[](unsigned,double &) noexcept {return false;}));
    assert(!q.acquire());
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            p = pathlib.Path(tmp)
            (p / "test.cpp").write_text(source)
            subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17",
                            "-I", str(ROOT / "devEcmcSup/com"),
                            str(p / "test.cpp"), "-o", str(p / "test")], check=True)
            subprocess.run([str(p / "test")], check=True)

if __name__ == "__main__":
    unittest.main()
