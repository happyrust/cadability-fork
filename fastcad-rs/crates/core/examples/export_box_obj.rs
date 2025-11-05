use std::error::Error;
use std::path::Path;

use fastcad_core::{brep::Solid, math::Point3, solid_to_obj, tolerance::Tolerance};

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args();
    let _ = args.next();
    let output = args.next().unwrap_or_else(|| "axis_box.obj".to_string());
    let output_path = Path::new(&output);

    let solid = Solid::axis_aligned_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))?;
    let obj = solid_to_obj(&solid, Tolerance::default());
    std::fs::write(output_path, obj)?;

    println!("OBJ 导出成功: {}", output_path.display());
    Ok(())
}
