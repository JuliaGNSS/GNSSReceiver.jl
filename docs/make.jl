using Documenter
using GNSSReceiver

# The GUI screenshot lives once in the repo at `media/output.png` (also used by the
# README). Copy it into the docs assets at build time rather than committing a second
# copy, so there is a single source of truth. The generated copy is git-ignored.
let src = joinpath(@__DIR__, "..", "media", "output.png"),
    dst = joinpath(@__DIR__, "src", "assets", "gui.png")

    mkpath(dirname(dst))
    cp(src, dst; force = true)
end

makedocs(
    sitename = "GNSSReceiver.jl",
    # `gui` is defined in the `Dashboard` submodule (which keeps the Tachikoma namespace out
    # of `GNSSReceiver`) and re-imported into the parent, so list both. The file readers are
    # re-exported from SignalChannels, whose docstrings are only found if it is listed too.
    modules = [GNSSReceiver, GNSSReceiver.Dashboard, GNSSReceiver.SignalChannels],
    # The API reference shows only the part of SignalChannels that matters here.
    checkdocs_ignored_modules = [GNSSReceiver.SignalChannels],
    # An installed package is no Git repository, so say where its source links should point.
    remotes = Dict(
        pkgdir(GNSSReceiver.SignalChannels) => (
            Remotes.GitHub("JuliaGNSS", "SignalChannels.jl"),
            "v$(pkgversion(GNSSReceiver.SignalChannels))",
        ),
    ),
    authors = "JuliaGNSS",
    format = Documenter.HTML(
        prettyurls = get(ENV, "CI", nothing) == "true",
        canonical = "https://JuliaGNSS.github.io/GNSSReceiver.jl",
    ),
    pages = [
        "Home" => "index.md",
        "Getting Started" => "getting_started.md",
        "Acquisition & Tracking Parameters" => "parameters.md",
        "Worked Example (Real Data)" => "example.md",
        "Custom Receiver Output" => "custom_output.md",
        "RINEX Output" => "rinex.md",
        "Graphical User Interface" => "gui.md",
        "Hardware Correlator" => "hardware_correlator.md",
        "API Reference" => "api.md",
    ],
    checkdocs = :exports,
    # `write_to_file` is re-exported from SignalChannels too, but `api.md` only links to its
    # documentation there; tolerate that (and any other missing-docs) as a warning.
    warnonly = [:missing_docs],
)

deploydocs(
    repo = "github.com/JuliaGNSS/GNSSReceiver.jl.git",
    devbranch = "main",
    push_preview = true,
)
