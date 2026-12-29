using System.Globalization;

namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// A deliberately minimal assertion harness.
/// </summary>
/// <remarks>
/// <para>
/// This is not a substitute for a test framework — it exists because these checks must be
/// runnable as a single self-contained executable next to a staged native directory, with
/// no test host in the way. When a P/Invoke signature is wrong the process dies with an
/// access violation, and a test runner reports that as "the host crashed" while printing
/// nothing about which check was in flight. Printing every check's actual value as it runs
/// means the last line of output names the culprit.
/// </para>
/// <para>
/// Every number asserted here is a known answer: closed-form geometry, or a value measured
/// on real vendor parts and recorded because a wrong one shipped once.
/// </para>
/// </remarks>
internal static class Check
{
    private static readonly List<string> Failures = [];
    private static string _section = "(none)";

    internal static int Passed { get; private set; }

    internal static int Failed => Failures.Count;

    internal static void Section(string name)
    {
        _section = name;
        Console.WriteLine();
        Console.WriteLine($"── {name}");
    }

    /// <summary>Asserts a boolean condition.</summary>
    internal static void That(string what, bool ok, string? detail = null)
    {
        if (ok)
        {
            Passed++;
            Console.WriteLine($"   ok    {what}{(detail is null ? "" : $"  [{detail}]")}");
        }
        else
        {
            Record(what, detail ?? "condition was false");
        }
    }

    /// <summary>Asserts equality within an absolute tolerance.</summary>
    internal static void Near(string what, double actual, double expected, double tolerance = 1e-6)
    {
        double delta = Math.Abs(actual - expected);

        if (delta <= tolerance && !double.IsNaN(actual))
        {
            Passed++;
            Console.WriteLine($"   ok    {what} = {Format(actual)}");
        }
        else
        {
            Record(
                what,
                $"expected {Format(expected)}, got {Format(actual)} (off by {Format(delta)}, tolerance {Format(tolerance)})");
        }
    }

    /// <summary>
    /// Asserts equality within a relative tolerance. Preferred for integrated quantities:
    /// a volume of 9,869 and a length of 0.05 do not deserve the same absolute bar.
    /// </summary>
    internal static void NearRel(string what, double actual, double expected, double relative = 1e-9)
    {
        double scale = Math.Max(Math.Abs(expected), 1e-12);
        Near(what, actual, expected, scale * relative);
    }

    internal static void Equal(string what, int actual, int expected)
    {
        if (actual == expected)
        {
            Passed++;
            Console.WriteLine($"   ok    {what} = {actual}");
        }
        else
        {
            Record(what, $"expected {expected}, got {actual}");
        }
    }

    /// <summary>
    /// Asserts equality for anything comparable. Constrained to <c>notnull</c> rather than
    /// <see cref="IEquatable{T}"/> on purpose: enum types do not implement that interface,
    /// and asserting on a <see cref="ShapeType"/> or <see cref="SurfaceType"/> is most of
    /// what this is for.
    /// </summary>
    internal static void Equal<T>(string what, T actual, T expected)
        where T : notnull
    {
        if (EqualityComparer<T>.Default.Equals(actual, expected))
        {
            Passed++;
            Console.WriteLine($"   ok    {what} = {actual}");
        }
        else
        {
            Record(what, $"expected {expected}, got {actual}");
        }
    }

    /// <summary>Asserts a point matches, component-wise.</summary>
    internal static void NearPoint(
        string what,
        Point3d actual,
        Point3d expected,
        double tolerance = 1e-6)
    {
        double delta = actual.DistanceTo(expected);

        if (delta <= tolerance)
        {
            Passed++;
            Console.WriteLine($"   ok    {what} = {actual}");
        }
        else
        {
            Record(what, $"expected {expected}, got {actual} (off by {Format(delta)})");
        }
    }

    internal static void Less(string what, double actual, double limit)
    {
        if (actual < limit)
        {
            Passed++;
            Console.WriteLine($"   ok    {what} = {Format(actual)} < {Format(limit)}");
        }
        else
        {
            Record(what, $"expected < {Format(limit)}, got {Format(actual)}");
        }
    }

    internal static void Greater(string what, double actual, double limit)
    {
        if (actual > limit)
        {
            Passed++;
            Console.WriteLine($"   ok    {what} = {Format(actual)} > {Format(limit)}");
        }
        else
        {
            Record(what, $"expected > {Format(limit)}, got {Format(actual)}");
        }
    }

    /// <summary>Asserts that an operation throws <typeparamref name="TException"/>.</summary>
    internal static void Throws<TException>(string what, Action action)
        where TException : Exception
    {
        try
        {
            action();
            Record(what, $"expected {typeof(TException).Name}, nothing was thrown");
        }
        catch (TException e)
        {
            Passed++;
            Console.WriteLine($"   ok    {what}  [{e.GetType().Name}]");
        }
        catch (Exception e)
        {
            Record(what, $"expected {typeof(TException).Name}, got {e.GetType().Name}: {e.Message}");
        }
    }

    /// <summary>Prints the summary and returns a process exit code.</summary>
    internal static int Report()
    {
        Console.WriteLine();
        Console.WriteLine(new string('═', 72));

        if (Failures.Count == 0)
        {
            Console.WriteLine($"PASS  {Passed}/{Passed} checks");
            return 0;
        }

        Console.WriteLine($"FAIL  {Passed} passed, {Failures.Count} failed");
        Console.WriteLine();

        foreach (string failure in Failures)
        {
            Console.WriteLine($"  ✗ {failure}");
        }

        return 1;
    }

    private static void Record(string what, string detail)
    {
        string message = $"[{_section}] {what}: {detail}";
        Failures.Add(message);
        Console.WriteLine($"   FAIL  {what}: {detail}");
    }

    private static string Format(double value) =>
        value.ToString("G8", CultureInfo.InvariantCulture);
}
