using System.Text.Json;
using System.Text.Json.Serialization;
using CADability;
using CADability.GeoObject;

namespace CADability.Tests;

[TestClass]
public class FastCadBRepTests
{
	private const double Tol = 1e-9;

	private static string FixturePath =>
		System.IO.Path.GetFullPath(System.IO.Path.Combine(AppContext.BaseDirectory,
			"..", "..", "..", "..", "..", "..",
			"fastcad-rs", "tests", "fixtures", "parametric_geometry.json"));

	[TestMethod]
	public void ParametricGeometry_MatchesFixture()
	{
		Assert.IsTrue(File.Exists(FixturePath), $"Fixture not found: {FixturePath}");
		var json = File.ReadAllText(FixturePath);
		var options = new JsonSerializerOptions
		{
			PropertyNameCaseInsensitive = true
		};
		var fixture = JsonSerializer.Deserialize<ParametricGeometryFixture>(json, options);
		Assert.IsNotNull(fixture, "Failed to deserialize fixture");

		foreach (var lineCase in fixture.Lines ?? Array.Empty<LineCase>())
		{
			var line = Line.TwoPoints(ToPoint(lineCase.Start), ToPoint(lineCase.End));

			foreach (var eval in lineCase.Evaluations ?? Array.Empty<CurveEvaluation>())
			{
				var point = line.PointAt(eval.Parameter);
				AssertPointEquals(point, eval.Point, $"{lineCase.Name}:Point({eval.Parameter})");
			}

			foreach (var deriv in lineCase.Derivatives ?? Array.Empty<CurveDerivative>())
			{
				var dir = line.DirectionAt(deriv.Parameter);
				AssertVectorEquals(dir, deriv.Vector, $"{lineCase.Name}:Derivative({deriv.Parameter})");
			}
		}

		foreach (var arcCase in fixture.Arcs ?? Array.Empty<ArcCase>())
		{
			var plane = new Plane(ToPoint(arcCase.Plane.Origin), ToVector(arcCase.Plane.UAxis), ToVector(arcCase.Plane.VAxis));
			var arc = Ellipse.Construct();
			arc.SetArcPlaneCenterRadiusAngles(plane, ToPoint(arcCase.Center), arcCase.Radius, arcCase.StartAngle,
				arcCase.SweepAngle);

			foreach (var eval in arcCase.Evaluations ?? Array.Empty<CurveEvaluation>())
			{
				var point = arc.PointAt(eval.Parameter);
				AssertPointEquals(point, eval.Point, $"{arcCase.Name}:Point({eval.Parameter})");
			}
		}

		foreach (var cylCase in fixture.CylindricalSurfaces ?? Array.Empty<CylindricalSurfaceCase>())
		{
			var directionX = cylCase.Radius * ToVector(cylCase.BasePlane.UAxis);
			var directionY = cylCase.Radius * ToVector(cylCase.BasePlane.VAxis);
			var directionZ = ToVector(cylCase.AxisDirection);
			var surface = new CylindricalSurface(ToPoint(cylCase.BasePlane.Origin), directionX, directionY, directionZ);

			foreach (var eval in cylCase.Evaluations ?? Array.Empty<SurfaceEvaluation>())
			{
				var point = surface.PointAt(new GeoPoint2D(eval.Uv[0], eval.Uv[1]));
				AssertPointEquals(point, eval.Point, $"{cylCase.Name}:Point({eval.Uv[0]},{eval.Uv[1]})");
			}

			foreach (var normal in cylCase.Normals ?? Array.Empty<SurfaceNormal>())
			{
				var vector = surface.GetNormal(new GeoPoint2D(normal.Uv[0], normal.Uv[1]));
				AssertVectorEquals(vector, normal.Vector, $"{cylCase.Name}:Normal({normal.Uv[0]},{normal.Uv[1]})");
			}
		}

		foreach (var coneCase in fixture.ConicalSurfaces ?? Array.Empty<ConicalSurfaceCase>())
		{
			var basePlane = coneCase.BasePlane;
			var surface = new ConicalSurface(
				ToPoint(coneCase.Apex),
				ToVector(basePlane.UAxis),
				ToVector(basePlane.VAxis),
				ToVector(coneCase.AxisDirection),
				coneCase.SemiAngle);

			foreach (var eval in coneCase.Evaluations ?? Array.Empty<SurfaceEvaluation>())
			{
				var point = surface.PointAt(new GeoPoint2D(eval.Uv[0], eval.Uv[1]));
				AssertPointEquals(point, eval.Point, $"{coneCase.Name}:Point({eval.Uv[0]},{eval.Uv[1]})");
			}

			foreach (var radius in coneCase.RadiusAtDistance ?? Array.Empty<RadiusSample>())
			{
				var point = surface.PointAt(new GeoPoint2D(0.0, radius.Distance));
				var axisDir = surface.Axis;
				axisDir.Norm();
				var apex = surface.Location;
				var vec = point - apex;
				var projected = (vec * axisDir) * axisDir;
				var radial = vec - projected;
				Assert.AreEqual(radius.Radius, radial.Length, 1e-6, $"{coneCase.Name}:Radius({radius.Distance})");
			}
		}
	}

	private static GeoPoint ToPoint(double[] values) => new(values[0], values[1], values[2]);

	private static GeoVector ToVector(double[] values) => new(values[0], values[1], values[2]);

	private static void AssertPointEquals(GeoPoint actual, double[] expected, string label)
	{
		Assert.AreEqual(expected[0], actual.x, Tol, $"{label} X");
		Assert.AreEqual(expected[1], actual.y, Tol, $"{label} Y");
		Assert.AreEqual(expected[2], actual.z, Tol, $"{label} Z");
	}

	private static void AssertVectorEquals(GeoVector actual, double[] expected, string label)
	{
		Assert.AreEqual(expected[0], actual.x, 1e-9, $"{label} X");
		Assert.AreEqual(expected[1], actual.y, 1e-9, $"{label} Y");
		Assert.AreEqual(expected[2], actual.z, 1e-9, $"{label} Z");
	}

	private sealed record ParametricGeometryFixture
	{
		[JsonPropertyName("lines")]
		public IReadOnlyList<LineCase>? Lines { get; init; }

		[JsonPropertyName("arcs")]
		public IReadOnlyList<ArcCase>? Arcs { get; init; }

		[JsonPropertyName("cylindrical_surfaces")]
		public IReadOnlyList<CylindricalSurfaceCase>? CylindricalSurfaces { get; init; }

		[JsonPropertyName("conical_surfaces")]
		public IReadOnlyList<ConicalSurfaceCase>? ConicalSurfaces { get; init; }
	}

	private sealed record LineCase
	{
		[JsonPropertyName("name")]
		public string Name { get; init; } = string.Empty;

		[JsonPropertyName("start")]
		public double[] Start { get; init; } = Array.Empty<double>();

		[JsonPropertyName("end")]
		public double[] End { get; init; } = Array.Empty<double>();

		[JsonPropertyName("evaluations")]
		public IReadOnlyList<CurveEvaluation>? Evaluations { get; init; }

		[JsonPropertyName("derivatives")]
		public IReadOnlyList<CurveDerivative>? Derivatives { get; init; }
	}

	private sealed record ArcCase
	{
		[JsonPropertyName("name")]
		public string Name { get; init; } = string.Empty;

		[JsonPropertyName("plane")]
		public PlaneDefinition Plane { get; init; } = new();

		[JsonPropertyName("center")]
		public double[] Center { get; init; } = Array.Empty<double>();

		[JsonPropertyName("radius")]
		public double Radius { get; init; }

		[JsonPropertyName("start_angle")]
		public double StartAngle { get; init; }

		[JsonPropertyName("sweep_angle")]
		public double SweepAngle { get; init; }

		[JsonPropertyName("evaluations")]
		public IReadOnlyList<CurveEvaluation>? Evaluations { get; init; }
	}

	private sealed record CylindricalSurfaceCase
	{
		[JsonPropertyName("name")]
		public string Name { get; init; } = string.Empty;

		[JsonPropertyName("base_plane")]
		public PlaneDefinition BasePlane { get; init; } = new();

		[JsonPropertyName("radius")]
		public double Radius { get; init; }

		[JsonPropertyName("axis_direction")]
		public double[] AxisDirection { get; init; } = Array.Empty<double>();

		[JsonPropertyName("evaluations")]
		public IReadOnlyList<SurfaceEvaluation>? Evaluations { get; init; }

		[JsonPropertyName("normals")]
		public IReadOnlyList<SurfaceNormal>? Normals { get; init; }
	}

	private sealed record ConicalSurfaceCase
	{
		[JsonPropertyName("name")]
		public string Name { get; init; } = string.Empty;

		[JsonPropertyName("apex")]
		public double[] Apex { get; init; } = Array.Empty<double>();

		[JsonPropertyName("axis_direction")]
		public double[] AxisDirection { get; init; } = Array.Empty<double>();

		[JsonPropertyName("base_plane")]
		public PlaneDefinition BasePlane { get; init; } = new();

		[JsonPropertyName("semi_angle")]
		public double SemiAngle { get; init; }

		[JsonPropertyName("evaluations")]
		public IReadOnlyList<SurfaceEvaluation>? Evaluations { get; init; }

		[JsonPropertyName("radius_at_distance")]
		public IReadOnlyList<RadiusSample>? RadiusAtDistance { get; init; }
	}

	private sealed record PlaneDefinition
	{
		[JsonPropertyName("origin")]
		public double[] Origin { get; init; } = Array.Empty<double>();

		[JsonPropertyName("u_axis")]
		public double[] UAxis { get; init; } = Array.Empty<double>();

		[JsonPropertyName("v_axis")]
		public double[] VAxis { get; init; } = Array.Empty<double>();
	}

	private sealed record CurveEvaluation
	{
		[JsonPropertyName("parameter")]
		public double Parameter { get; init; }

		[JsonPropertyName("point")]
		public double[] Point { get; init; } = Array.Empty<double>();
	}

	private sealed record CurveDerivative
	{
		[JsonPropertyName("parameter")]
		public double Parameter { get; init; }

		[JsonPropertyName("order")]
		public int Order { get; init; }

		[JsonPropertyName("vector")]
		public double[] Vector { get; init; } = Array.Empty<double>();
	}

	private sealed record SurfaceEvaluation
	{
		[JsonPropertyName("uv")]
		public double[] Uv { get; init; } = Array.Empty<double>();

		[JsonPropertyName("point")]
		public double[] Point { get; init; } = Array.Empty<double>();
	}

	private sealed record SurfaceNormal
	{
		[JsonPropertyName("uv")]
		public double[] Uv { get; init; } = Array.Empty<double>();

		[JsonPropertyName("vector")]
		public double[] Vector { get; init; } = Array.Empty<double>();
	}

	private sealed record RadiusSample
	{
		[JsonPropertyName("distance")]
		public double Distance { get; init; }

		[JsonPropertyName("radius")]
		public double Radius { get; init; }
	}
}
