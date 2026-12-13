//! LibreCorsa, the Rust and gpui edition: a racing simulator on the LibreCorsa physics model, from the cockpit in 3D
//! or from above on the map.

mod app;
mod drive;
mod hud;
mod theme;
mod view;
mod view3d;

use gpui::*;
use gpui_platform::application;

fn main() {
    application().run(|cx: &mut App| {
        theme::load_fonts(cx);
        let bounds = Bounds::centered(None, size(px(1600.0), px(900.0)), cx);
        let opened = cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                titlebar: Some(TitlebarOptions { title: Some("LibreCorsa".into()), ..Default::default() }),
                ..Default::default()
            },
            |window, cx| {
                let view = cx.new(app::LibreCorsa::new);
                let focus = view.read(cx).focus_handle().clone();
                window.focus(&focus, cx);
                view
            },
        );
        cx.spawn(async move |cx| {
            if let Err(e) = opened.await {
                eprintln!("librecorsa: could not open the window: {e:#}");
                cx.update(|cx| cx.quit());
            }
            anyhow::Ok(())
        })
        .detach();
        cx.activate(true);
    });
}
