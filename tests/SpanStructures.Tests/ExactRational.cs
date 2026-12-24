using System.Numerics;

namespace SpanStructures.Tests
{
    /// <summary>Exact rational number for the oracles; integer inputs only.</summary>
    internal readonly struct Q
    {
        private readonly BigInteger _n, _d;
        private Q(BigInteger n, BigInteger d)
        {
            if (d.Sign < 0) { n = -n; d = -d; }
            var g = BigInteger.GreatestCommonDivisor(n, d);
            if (!g.IsZero && !g.IsOne) { n /= g; d /= g; }
            _n = n; _d = d;
        }
        public static Q Zero => new Q(0, 1);
        public static Q One => new Q(1, 1);
        public static Q Of(double v) => new Q(new BigInteger(v), 1);
        public static Q operator +(Q a, Q b) => new Q(a._n * b._d + b._n * a._d, a._d * b._d);
        public static Q operator -(Q a, Q b) => new Q(a._n * b._d - b._n * a._d, a._d * b._d);
        public static Q operator *(Q a, Q b) => new Q(a._n * b._n, a._d * b._d);
        public static Q operator /(Q a, Q b) => new Q(a._n * b._d, a._d * b._n);
        public static bool operator <=(Q a, Q b) => a._n * b._d <= b._n * a._d;
        public static bool operator >=(Q a, Q b) => a._n * b._d >= b._n * a._d;
        public static bool operator <(Q a, Q b) => a._n * b._d < b._n * a._d;
        public static bool operator >(Q a, Q b) => a._n * b._d > b._n * a._d;
        public bool IsZero => _n.IsZero;
        public double ToDouble() => (double)_n / (double)_d;
    }
}
