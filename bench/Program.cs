// Entry point shared by the CoreCLR project (PortableBench.csproj) and the Mono runner (Mono/PortableBench.Mono.csproj).
namespace SpanStructures.Benchmarks
{
    public static class Program
    {
        public static void Main() => PortableBench.Run();
    }
}
