using System.Runtime.InteropServices;
using CADability.GeoObject;

namespace FastCAD.RustBridge;

public interface IRustKernel
{
	RustSolidHandle MakeAxisAlignedBox(GeoPoint min, GeoPoint max, FcTolerance tolerance = default);
	RustSolidHandle BooleanOperation(RustSolidHandle a, RustSolidHandle b, FcBooleanOp operation, FcTolerance tolerance = default);
	bool ContainsPoint(RustSolidHandle solid, GeoPoint point, FcTolerance tolerance = default);
	string Version { get; }
}

public sealed class RustKernel : IRustKernel
{
	private readonly string version;

	private RustKernel(string version)
	{
		this.version = version;
	}

	public static bool TryCreate(out RustKernel? kernel, out string? error)
	{
		try
		{
			var version = NativeMethods.fcdr_version_string();
			if (string.IsNullOrWhiteSpace(version))
			{
				error = "fastcad_ffi returned empty version string.";
				kernel = null;
				return false;
			}

			kernel = new RustKernel(version);
			error = null;
			return true;
		}
		catch (DllNotFoundException ex)
		{
			error = ex.Message;
			kernel = null;
			return false;
		}
		catch (EntryPointNotFoundException ex)
		{
			error = ex.Message;
			kernel = null;
			return false;
		}
	}

	public string Version => version;

	public RustSolidHandle MakeAxisAlignedBox(GeoPoint min, GeoPoint max, FcTolerance tolerance = default)
	{
		tolerance = NormalizeTolerance(tolerance);
		var status = FcStatus.Create();
		var handle = NativeMethods.fcdr_make_aabb(FcPoint3.From(min), FcPoint3.From(max), tolerance, ref status);
		using var guard = new StatusGuard(status);
		guard.ThrowIfError("fcdr_make_aabb");
		return new RustSolidHandle(handle);
	}

	public RustSolidHandle BooleanOperation(RustSolidHandle a, RustSolidHandle b, FcBooleanOp operation, FcTolerance tolerance = default)
	{
		if (a is null) throw new ArgumentNullException(nameof(a));
		if (b is null) throw new ArgumentNullException(nameof(b));
		if (a.IsInvalid) throw new ArgumentException("Handle is invalid.", nameof(a));
		if (b.IsInvalid) throw new ArgumentException("Handle is invalid.", nameof(b));

		tolerance = NormalizeTolerance(tolerance);
		var status = FcStatus.Create();
		var handle = NativeMethods.fcdr_boolean(a.RawValue, b.RawValue, (uint)operation, tolerance, ref status);
		using var guard = new StatusGuard(status);
		guard.ThrowIfError("fcdr_boolean");
		return new RustSolidHandle(handle);
	}

	public bool ContainsPoint(RustSolidHandle solid, GeoPoint point, FcTolerance tolerance = default)
	{
		if (solid is null) throw new ArgumentNullException(nameof(solid));
		if (solid.IsInvalid) throw new ArgumentException("Handle is invalid.", nameof(solid));

		tolerance = NormalizeTolerance(tolerance);
		var status = FcStatus.Create();
		var isInside = NativeMethods.fcdr_solid_contains_point(solid.RawValue, FcPoint3.From(point), tolerance, ref status);
		using var guard = new StatusGuard(status);
		guard.ThrowIfError("fcdr_solid_contains_point");
		return isInside;
	}

	private static FcTolerance NormalizeTolerance(FcTolerance tolerance) =>
		Math.Abs(tolerance.Distance) < double.Epsilon && Math.Abs(tolerance.Angle) < double.Epsilon
			? FcTolerance.Default
			: tolerance;
}

public sealed class RustSolidHandle : SafeHandle
{
	internal RustSolidHandle(ulong rawValue) : base(IntPtr.Zero, ownsHandle: true)
	{
		if (rawValue != 0)
		{
			SetHandle(ToIntPtr(rawValue));
		}
	}

	public RustSolidHandle() : base(IntPtr.Zero, ownsHandle: true)
	{
	}

	internal ulong RawValue => ToUInt64(handle);

	public override bool IsInvalid => handle == IntPtr.Zero;

	protected override bool ReleaseHandle()
	{
		if (!IsInvalid)
		{
			NativeMethods.fcdr_solid_free(RawValue);
		}
		SetHandle(IntPtr.Zero);
		return true;
	}

	private static IntPtr ToIntPtr(ulong value) => unchecked((IntPtr)(long)value);

	private static ulong ToUInt64(IntPtr value) => unchecked((ulong)value.ToInt64());
}

public enum FcBooleanOp : uint
{
	Union = 0,
	Intersection = 1,
	Difference = 2
}

[StructLayout(LayoutKind.Sequential)]
public struct FcTolerance
{
	public double Distance;
	public double Angle;

	public static FcTolerance Default => new FcTolerance(1e-9, 1e-9);

	public FcTolerance(double distance, double angle)
	{
		Distance = distance;
		Angle = angle;
	}

	public static implicit operator FcTolerance((double distance, double angle) tuple) =>
		new(tuple.distance, tuple.angle);
}

[StructLayout(LayoutKind.Sequential)]
internal readonly struct FcPoint3
{
	public readonly double X;
	public readonly double Y;
	public readonly double Z;

	private FcPoint3(double x, double y, double z)
	{
		X = x;
		Y = y;
		Z = z;
	}

	public static FcPoint3 From(GeoPoint point) => new(point.x, point.y, point.z);
}

internal enum FcStatusCode : uint
{
	Ok = 0,
	InvalidArgument = 1,
	NotFound = 2,
	KernelError = 3,
	Panic = 0xFFFF
}

[StructLayout(LayoutKind.Sequential)]
internal struct FcStatus
{
	public FcStatusCode Code;
	public IntPtr Message;

	public static FcStatus Create() => new() { Code = FcStatusCode.Ok, Message = IntPtr.Zero };

	public bool Success => Code == FcStatusCode.Ok;
}

internal readonly ref struct StatusGuard
{
	private readonly FcStatus status;

	public StatusGuard(FcStatus status)
	{
		this.status = status;
	}

	public void Dispose()
	{
		if (status.Message != IntPtr.Zero)
		{
			NativeMethods.fcdr_string_free(status.Message);
		}
	}

	public void ThrowIfError(string operation)
	{
		if (status.Success) return;

		var message = status.Message != IntPtr.Zero
			? Marshal.PtrToStringUTF8(status.Message)
			: null;
		throw new RustKernelException($"{operation} failed with status {status.Code}: {message ?? "unknown error"}");
	}
}

public sealed class RustKernelException : Exception
{
	public RustKernelException(string message) : base(message)
	{
	}
}

internal static class NativeMethods
{
	private const string LibraryName = "fastcad_ffi";

	[DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl, EntryPoint = "fcdr_version_string")]
	private static extern IntPtr fcdr_version_string_internal();

	public static string fcdr_version_string()
	{
		var ptr = fcdr_version_string_internal();
		return ptr == IntPtr.Zero ? string.Empty : Marshal.PtrToStringUTF8(ptr) ?? string.Empty;
	}

	[DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
	public static extern ulong fcdr_make_aabb(FcPoint3 min, FcPoint3 max, FcTolerance tol, ref FcStatus status);

	[DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
	public static extern void fcdr_solid_free(ulong handle);

	[DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
	public static extern ulong fcdr_boolean(ulong a, ulong b, uint operation, FcTolerance tol, ref FcStatus status);

	[DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
	[return: MarshalAs(UnmanagedType.I1)]
	public static extern bool fcdr_solid_contains_point(ulong handle, FcPoint3 point, FcTolerance tol, ref FcStatus status);

	[DllImport(LibraryName, CallingConvention = CallingConvention.Cdecl)]
	public static extern void fcdr_string_free(IntPtr pointer);
}
