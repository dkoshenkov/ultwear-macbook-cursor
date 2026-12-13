use clap::{Parser, Subcommand};

#[derive(Parser, Debug)]
#[command(
    name = "ult-probe",
    about = "Sony ULT WEAR на macOS. Запуск без параметров показывает службы Bluetooth и HID.",
    disable_help_subcommand = true,
    after_help = "--tap включает клик при Play/Pause, в том числе при возможной автопаузе.\nПримеры запуска\n  ult-probe --pointer 60 --tap\n  ult-probe --pointer 60 24 16\n  ult-probe --pointer 0 --live --report motion.html\n  ult-probe --tap-test 30\n\nControl+Option останавливает управление, Shift+Option задаёт центр заново."
)]
pub struct Cli {
    #[command(subcommand)]
    pub mode: Option<Mode>,
}

#[derive(Subcommand, Debug, PartialEq)]
pub enum Mode {
    /// Наблюдать за сообщениями Sony MDR от 1 до 300 секунд
    #[command(long_flag = "listen")]
    Listen {
        #[arg(value_name = "СЕКУНДЫ", value_parser = clap::value_parser!(u64).range(1..=300))]
        seconds: u64,
    },
    /// Вывести показания трекера головы за 1–300 секунд
    #[command(long_flag = "gyro")]
    Gyro {
        #[arg(value_name = "СЕКУНДЫ", value_parser = clap::value_parser!(u64).range(1..=300))]
        seconds: u64,
    },
    /// Только считать команды Play/Pause за 1–300 секунд без перемещений и кликов
    #[command(long_flag = "tap-test")]
    TapTest {
        #[arg(value_name = "СЕКУНДЫ", value_parser = clap::value_parser!(u64).range(1..=300))]
        seconds: u64,
    },
    /// Управлять курсором основного экрана движениями головы
    #[command(long_flag = "pointer")]
    Pointer {
        /// Длительность от 3 секунд, 0 для работы без таймера
        #[arg(default_value = "0", value_name = "СЕКУНДЫ", value_parser = duration)]
        seconds: u64,
        /// Два угла от центра до краёв в градусах от 2 до 80, по умолчанию 18 и 12
        #[arg(value_names = ["X", "Y"], num_args = 2, value_parser = angle)]
        angles: Vec<f64>,
        /// Левый клик по Play/Pause. Срабатывание возможно и при автопаузе
        #[arg(long)]
        tap: bool,
        /// Показывать движение в браузере в реальном времени
        #[arg(long)]
        live: bool,
        /// Сохранить локальный график движения после сеанса в новый HTML-файл
        #[arg(long, value_name = "ПУТЬ.html")]
        report: Option<std::path::PathBuf>,
    },
}

fn duration(s: &str) -> Result<u64, &'static str> {
    match s.parse() {
        Ok(0) => Ok(0),
        Ok(n @ 3..) => Ok(n),
        Ok(_) => Err("Для калибровки нужно хотя бы 3 секунды. Укажите 0 для работы без таймера."),
        Err(_) => Err("Укажите целое число секунд или 0."),
    }
}

fn angle(s: &str) -> Result<f64, &'static str> {
    s.parse()
        .ok()
        .filter(|n| (2.0..=80.0).contains(n))
        .ok_or("Угол до края должен быть от 2 до 80 градусов.")
}

#[cfg(test)]
#[path = "tests/cli.rs"]
mod tests;
