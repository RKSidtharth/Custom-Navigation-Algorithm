"""Differential validation of contact decisions using polynomial roots."""
import numpy as np
from experiments.phase4.bench import minimum


def check():
    rng = np.random.default_rng(823)
    for _ in range(10000):
        x,v,w = rng.random(3)
        a,b = rng.uniform(-4,4,(2,2))
        # Relative coordinates as polynomials, coefficients in ascending order.
        rx = [x-a[0],v,(w-v)/2]
        ry = [-a[1],a[1]-b[1],0.]
        squared = np.convolve(rx,rx)+np.convolve(ry,ry)
        roots = np.roots((squared[1:]*np.arange(1,5))[::-1])
        points = [0.,1.]+[t.real for t in roots if abs(t.imag)<1e-9 and 0<t.real<1]
        ref = min(np.polyval(squared[::-1],points))
        found = minimum(x,v,w,a,b)
        assert (found<=.730000001)==(ref<=.730000001**2)
    print('10,000 contact classifications matched the polynomial-root reference.')


if __name__=='__main__':
    check()
