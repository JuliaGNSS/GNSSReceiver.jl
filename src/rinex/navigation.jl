# The navigation file: what the decoders of the satellites being tracked have decoded.
# Turning a decoded message into RINEX records — ephemerides, ionosphere models, system time
# offsets, Earth orientation parameters and leap seconds — is RINEXParser's, through its
# GNSSDecoder extension (`navigation_records`); this side only picks the decoders and
# supplies the observation's year.

# Everything the tracked satellites' decoders have for the navigation file, `nothing`
# without one. RINEXParser leaves out what the file has already, so offering all of it every
# time is the documented way to write each record exactly once.
function build_nav_records(logger::RinexLogger, receiver_state)
    (; config, approximate_year) = logger
    isnothing(config.nav_file) && return nothing
    decoders = GNSSDecoderState[]
    for (group_key, sat_states) in pairs(receiver_state.receiver_sat_states)
        haskey(logger.layouts, group_key) || continue
        for sat_state in sat_states
            # A message without an ephemeris record is reported as soon as it is seen, not
            # once it is complete. What else it broadcasts is written all the same.
            has_rinex_ephemeris(sat_state.decoder; config.version) ||
                warn_unsupported_ephemeris(logger, group_key)
            push!(decoders, sat_state.decoder)
        end
    end
    # The records' week is the decoder's (GNSSDecoder's `get_broadcast_week`), the GPS L1 C/A
    # rollover resolved against the observation's year as for the PVT solution, so a written
    # ephemeris and the fix never disagree about the cycle a recording is in.
    navigation = navigation_records(decoders; approximate_year, config.version)
    # Configured leap seconds are written as given, not replaced by the broadcast ones.
    isnothing(config.leap_seconds) || (navigation.header.leap_seconds = nothing)
    navigation
end

function warn_unsupported_ephemeris(logger::RinexLogger, group_key::Symbol)
    group_key in logger.warned_signals && return nothing
    push!(logger.warned_signals, group_key)
    @warn "RINEX $(logger.config.version) has no ephemeris record for the message decoded " *
          "on $group_key, so its ephemerides are not written (see " *
          "`RINEXParser.rinex_ephemeris` for the messages each version has one for). " *
          "Observations of $group_key are unaffected."
    nothing
end
