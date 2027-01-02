using System.Runtime.CompilerServices;

// The native containers in Unity/ are a separate assembly there and share the code behind the mixed trees.
[assembly: InternalsVisibleTo("SpanStructures.Unity")]
