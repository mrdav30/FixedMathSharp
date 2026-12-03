# Fixed-point assertions

Write readable assertions for fixed-point tests. Check scalars, 2D and 3D
vectors, quaternions, and matrices with explicit numeric tolerances.

## Install

| Profile  | .NET CLI                                                  |
| -------- | --------------------------------------------------------- |
| Standard | `dotnet add package FixedMathSharp.FluentAssertions`      |
| Lean     | `dotnet add package FixedMathSharp.FluentAssertions.Lean` |

Match the assertions profile to the core math package your tests use. Both
variants target .NET Standard 2.1 and .NET 10.

## Example

```csharp
using FixedMathSharp;
using FixedMathSharp.Assertions;

var actual = Fixed64.FromDecimal(1.2501m);
var expected = Fixed64.FromDecimal(1.25m);
var tolerance = Fixed64.FromDecimal(0.001m);
actual.Should().BeApproximately(
    expected, tolerance);
```

Use a tolerance that matches the operation's error budget. Approximate
assertions that accept an omitted tolerance use `Fixed64.Epsilon`.

- [Getting started](https://mrdav30.github.io/FixedMathSharp/guides/getting-started.html)
- [Assertions API reference](https://mrdav30.github.io/FixedMathSharp/api/FixedMathSharp.Assertions.html)
- [Fixed64 representation guide](https://mrdav30.github.io/FixedMathSharp/guides/fixed64-representation.html)
- [MIT License](https://github.com/mrdav30/FixedMathSharp/blob/main/LICENSE)
