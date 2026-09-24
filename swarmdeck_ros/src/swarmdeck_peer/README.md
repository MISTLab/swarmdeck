# SwarmDeck peer

## Planner-product failure status

The bridge publishes the worker's latest build outcome as
`peer_slam.product_error` on the mapping authority. The adapter/server carry it
into `robot_state` while a product authority is available. An empty string means
success, `null` means no worker outcome is available, and a nonempty string names
the failure. See [the mapping README](../swarmdeck_mapping/README.md#failed-product-builds)
for the worker/product contract.

**This diagnostic is not always sent.** When the bridge sends `resetting`, the
adapter/server clear `peer_slam`, so `product_error` disappears from `robot_state`.
This includes failure of the very first build, an authority stall longer than the
10-second resend bound, or a frozen product revision falling out of the bridge's
4096-revision frame history followed by expiry of that resend bound. A missing
field therefore does **not** establish that mapping recovered. The worker's
`mola/worker.json` and peer `status.json.product_error` remain local diagnostic
sources. An always-sent status/dashboard alert is separate controller work.
