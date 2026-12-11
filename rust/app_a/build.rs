#[path = "../build.rs"]
mod link;

fn main() {
    link::image("app_a");
}
