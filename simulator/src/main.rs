use anyhow::{Result, ensure};
use std::{env, fs, path::PathBuf};
fn main() -> Result<()> {
    let mut args: Vec<_> = env::args().skip(1).collect();
    let original = args
        .iter()
        .position(|s| s == "--original")
        .map(|i| args.remove(i))
        .is_some();
    let layout = if original {
        0
    } else if args.iter().any(|s| s == "--reversed") {
        1
    } else {
        2
    };
    args.retain(|s| s != "--reversed");
    let mut gap = sweep_sim::DEFAULT_GAP;
    let mut size = sweep_sim::DEFAULT_SIZE;
    let mut ipd = 64.;
    let mut sub = 6usize;
    let mut led_gap = None;
    if let Some(i) = args.iter().position(|s| s == "--led-gap") {
        ensure!(i + 1 < args.len(), "--led-gap 需要毫米数");
        led_gap = Some(args[i + 1].parse::<f32>()?);
        args.drain(i..=i + 1);
    }
    if let Some(i) = args.iter().position(|s| s == "--ipd") {
        ensure!(i + 1 < args.len(), "--ipd 需要毫米数");
        ipd = args[i + 1].parse()?;
        ensure!((0. ..=80.).contains(&ipd), "瞳距 0–80 mm");
        args.drain(i..=i + 1);
    }
    if let Some(i) = args.iter().position(|s| s == "--sub") {
        ensure!(i + 1 < args.len(), "--sub 需要倍率");
        sub = args[i + 1].parse()?;
        ensure!([1, 3, 6].contains(&sub), "细分 1/3/6");
        args.drain(i..=i + 1);
    }
    if let Some(i) = args.iter().position(|s| s == "--size") {
        ensure!(i + 1 < args.len(), "--size 需要模型最长边毫米数");
        size = args[i + 1].parse()?;
        ensure!((10. ..=160.).contains(&size), "模型最长边范围 10–160 mm");
        args.drain(i..=i + 1);
    }
    if let Some(i) = args.iter().position(|s| s == "--gap") {
        ensure!(i + 1 < args.len(), "--gap 需要毫米数");
        gap = args[i + 1].parse()?;
        ensure!((30. ..=90.).contains(&gap), "镜间距必须在 30–90 mm 内");
        args.drain(i..=i + 1);
    }
    ensure!(
        args.len() == 1 || args.len() == 6 || args.len() == 7,
        "用法：sweep-sim 输出目录 [镜片数 帧率 转/秒 帧号(从0起) 视角度数 [模型.obj|模型.stl]] [--gap 毫米] [--size 毫米] [--led-gap 毫米] [--original|--reversed]"
    );
    let dir = PathBuf::from(&args[0]);
    let (p, f, r, k, a) = if args.len() >= 6 {
        (
            args[1].parse()?,
            args[2].parse()?,
            args[3].parse()?,
            args[4].parse()?,
            args[5].parse()?,
        )
    } else {
        (6, 6000, 25, 0, -90)
    };
    ensure!(
        [4, 6].contains(&p)
            && [3000, 6000, 9000].contains(&f)
            && [10, 20, 25, 30].contains(&r)
            && k < f / r * sub,
        "参数超出支持档位"
    );
    let model = if let Some(path) = args.get(6) {
        let ext = std::path::Path::new(path)
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        ensure!(ext == "obj" || ext == "stl", "需要 OBJ / STL 模型");
        ensure!(
            fs::metadata(path)?.len() <= sweep_sim::mesh::MAX_BYTES as u64,
            "文件超过 6 MiB"
        );
        sweep_sim::mesh::Mesh::read(&fs::read(path)?, ext == "stl")?
    } else {
        sweep_sim::mesh::Mesh::read(sweep_sim::mesh::DEMO.as_bytes(), false)?
    };
    use sweep_sim::Scan;
    let min = Scan::min_led_gap(p);
    let led_gap = led_gap.unwrap_or(min);
    ensure!(
        (min..=Scan::MAX_LED_GAP).contains(&led_gap),
        "{p} 对镜的 LED 间隙范围为 {min}–{} mm",
        Scan::MAX_LED_GAP
    );
    let s = Scan::with_layout(p, f, r, &model, gap, size, ipd, sub, led_gap, layout);
    let k = if args.len() == 1 {
        s.initial_frame()
    } else {
        k
    };
    println!(
        "虚屏中心沿实体 LED 法线：调度相位跨度 {:.2} mm，有可见像素的相位跨度 {:.2} mm",
        s.sweep_span(false),
        s.sweep_span(true)
    );
    fs::create_dir_all(&dir)?;
    fs::write(dir.join("frame.svg"), sweep_sim::svg(&s, k, a))?;
    fs::write(dir.join("pixels.csv"), s.csv())?;
    let emitted: usize = s.frames.iter().map(|f| f.pixels.len()).sum();
    let visible = s
        .frames
        .iter()
        .flat_map(|f| &f.pixels)
        .filter(|p| p.visible)
        .count();
    println!(
        "{} 相位采样/转，发光 {} 像素次，双眼并集 {} 像素次；输出 {}",
        s.frames.len(),
        emitted,
        visible,
        dir.display()
    );
    Ok(())
}
