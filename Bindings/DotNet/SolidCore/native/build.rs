// On macOS a dylib records its own install name, which programs linking it copy as the path to load it from.
// The default is the build directory's absolute path; @rpath makes the library relocatable (an app bundle or a
// NuGet runtimes/osx-arm64/native folder sets the search path). Nothing to do on other targets.
fn main() {
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("macos") {
        println!("cargo:rustc-cdylib-link-arg=-Wl,-install_name,@rpath/libsolidcore_native.dylib");
    }
}
