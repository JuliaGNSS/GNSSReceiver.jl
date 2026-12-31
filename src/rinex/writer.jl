# Drain the record channel into the RINEX files. All file I/O — and all of RINEXParser's
# state — lives here, off the tracking loop.
function spawn_rinex_writer(channel::Channel{RinexRecord}, obs_writer, nav_writer)
    Base.errormonitor(
        Threads.@spawn try
            for record in channel
                # Adds the header records until the first record is written, and leaves out
                # the records the file has and those that do not fit their fields
                # (`overflow = :skip`).
                isnothing(nav_writer) || write_navigation!(nav_writer, record.navigation)
                (isnothing(obs_writer) || isnothing(record.epoch)) && continue
                # The receiver's own position and the broadcast leap seconds are known no
                # earlier than the first epoch — which is the epoch that writes the header,
                # so it can still take them.
                header_written(obs_writer) || set_header!(
                    obs_writer;
                    approx_position = record.approx_position,
                    leap_seconds = record.leap_seconds,
                )
                write_epoch!(obs_writer, record.epoch)
            end
        finally
            # Close the channel as well: on a write failure the producer would otherwise
            # block on a full channel forever, stalling the tracking loop.
            close(channel)
            foreach(close, filter(!isnothing, (obs_writer, nav_writer)))
        end
    )
end
