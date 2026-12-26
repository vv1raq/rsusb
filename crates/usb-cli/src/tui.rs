use anyhow::Result;
use crossterm::ExecutableCommand;
use crossterm::event::{self, Event, KeyCode};
use crossterm::terminal::{
    EnterAlternateScreen, LeaveAlternateScreen, disable_raw_mode, enable_raw_mode,
};
use ratatui::Terminal;
use ratatui::layout::{Constraint, Direction, Layout};
use ratatui::style::{Modifier, Style};
use ratatui::text::Line;
use ratatui::widgets::{Block, Borders, List, ListItem, Paragraph};
use std::io::stdout;
use std::time::Duration;
use usb_core::{DeviceFilter, Host};

use crate::tree;

pub async fn run() -> Result<()> {
    let host = Host::new()?;
    let mut devices = host.enumerate().await?;
    let mut events: Vec<String> = Vec::new();

    enable_raw_mode()?;
    stdout().execute(EnterAlternateScreen)?;
    let mut terminal = Terminal::new(ratatui::backend::CrosstermBackend::new(stdout()))?;

    let res = loop {
        terminal.draw(|f| {
            let chunks = Layout::default()
                .direction(Direction::Vertical)
                .constraints([
                    Constraint::Min(8),
                    Constraint::Length(8),
                    Constraint::Length(1),
                ])
                .split(f.area());

            let items: Vec<ListItem> = devices
                .iter()
                .map(|d| ListItem::new(Line::from(tree::format_device_line(d))))
                .collect();
            let list = List::new(items).block(
                Block::default()
                    .borders(Borders::ALL)
                    .title("USB devices (r refresh, q quit)"),
            );
            f.render_widget(list, chunks[0]);

            let ev_items: Vec<ListItem> = events
                .iter()
                .rev()
                .take(20)
                .map(|e| ListItem::new(e.clone()))
                .collect();
            let ev = List::new(ev_items).block(
                Block::default()
                    .borders(Borders::ALL)
                    .title("Hotplug events"),
            );
            f.render_widget(ev, chunks[1]);

            let help = Paragraph::new(
                "q: quit | r: refresh | watch: use `usb-cli watch` for streaming logs",
            )
            .style(Style::default().add_modifier(Modifier::DIM));
            f.render_widget(help, chunks[2]);
        })?;

        if event::poll(Duration::from_millis(250))? {
            if let Event::Key(key) = event::read()? {
                match key.code {
                    KeyCode::Char('q') | KeyCode::Esc => break Ok(()),
                    KeyCode::Char('r') => {
                        devices = host.enumerate().await.unwrap_or_default();
                        events.push("[info] refreshed".into());
                    }
                    _ => {}
                }
            }
        }
        // Lightweight polling refresh keeps the TUI simple and portable.
        // A production version would multiplex crossterm events with the hotplug stream.
        let _ = &host;
        let _ = DeviceFilter::any();
    };

    disable_raw_mode()?;
    stdout().execute(LeaveAlternateScreen)?;
    res
}
