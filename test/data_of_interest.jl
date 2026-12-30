# Output structs for the tests of their consumers, which care about some of the fields only.
# Without further arguments a satellite is healthy, in lock and not in the vector loop.
satellite_data(;
    cn0 = 45.0dBHz,
    prompt = complex(1.0, 0.0),
    is_healthy = true,
    vector_controlled = false,
    is_ranging_ready = true,
    is_in_lock = true,
    time_in_lock = 10.0u"s",
) = GNSSReceiver.SatelliteDataOfInterest(
    cn0,
    prompt,
    is_healthy,
    vector_controlled,
    is_ranging_ready,
    is_in_lock,
    time_in_lock,
)

receiver_data(;
    sat_data::Dictionary{Tuple{Symbol,Int},S},
    pvt = nothing,
    pvt_status = isnothing(pvt) ? nothing : PositionVelocityTime.solved,
    runtime,
) where {S} = GNSSReceiver.ReceiverDataOfInterest{S}(
    sat_data,
    pvt,
    pvt_status,
    runtime,
    nothing,
    Dictionary{Tuple{Symbol,Int},ObservationResiduals}(),
)
