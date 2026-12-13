// FMOD Studio deck layout for the Wimblesoft CarEngine plugin (fmod_carengine.dll).
// Copy this file next to the DLL in a Studio plug-ins folder.
studio.plugins.registerPluginDescription("Wimblesoft CarEngine", {
    companyName: "Wimblesoft",
    productName: "CarEngineSynthesizer",
    parameters: {
        "Off-Load Level": { displayName: "Off Level" },
        "RPM Level Range": { displayName: "RPM Range" },
        "Idle Fade Start": { displayName: "Idle Start" },
        "Idle Fade Width": { displayName: "Idle Width" },
        "Grain Normalize": { displayName: "Normalize" },
    },
    deckUi: {
        deckWidgetType: studio.ui.deckWidgetType.Layout,
        layout: studio.ui.layoutType.HBoxLayout,
        spacing: 16,
        items: [
            {
                deckWidgetType: studio.ui.deckWidgetType.Layout,
                layout: studio.ui.layoutType.VBoxLayout,
                spacing: 10,
                contentsMargins: { left: 12, top: 6, right: 0, bottom: 6 },
                items: [
                    { deckWidgetType: studio.ui.deckWidgetType.DataDrop, binding: "Engine Data", fileNameFilters: "*.ces" },
                    { deckWidgetType: studio.ui.deckWidgetType.Button, binding: "Grain Normalize" },
                    { deckWidgetType: studio.ui.deckWidgetType.Button, binding: "Layer Lock" },
                    { deckWidgetType: studio.ui.deckWidgetType.Button, binding: "Flow" },
                ],
            },
            {
                deckWidgetType: studio.ui.deckWidgetType.Layout,
                layout: studio.ui.layoutType.GridLayout,
                spacing: 10,
                items: [
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, color: "#D9762B", row: 0, column: 0, binding: "RPM Ratio" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, color: "#D9762B", row: 0, column: 1, binding: "Load" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 0, column: 2, binding: "Pitch" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 0, column: 3, binding: "Balance" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 0, column: 4, binding: "Width" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 0, column: 5, binding: "RPM Smoothing" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 0, column: 6, binding: "Idle Ratio" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 1, column: 0, binding: "Blend Start" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 1, column: 1, binding: "Blend End" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 1, column: 2, binding: "Partial Level" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 1, column: 3, binding: "Full Load At" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 1, column: 4, binding: "Off-Load Level" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 1, column: 5, binding: "Load Smoothing" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 2, column: 0, binding: "Crossfade" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 2, column: 1, binding: "Loop Window" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 2, column: 2, binding: "RPM Level Range" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 2, column: 3, binding: "Idle Fade Start" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 2, column: 4, binding: "Idle Fade Width" },
                    { deckWidgetType: studio.ui.deckWidgetType.Dial, row: 2, column: 5, binding: "Idle Level" },
                ],
            },
            {
                deckWidgetType: studio.ui.deckWidgetType.Layout,
                layout: studio.ui.layoutType.VBoxLayout,
                contentsMargins: { left: 0, top: 8, right: 10, bottom: 10 },
                items: [
                    { deckWidgetType: studio.ui.deckWidgetType.Fader, color: "#D9762B", binding: "Volume", minimumWidth: 40, minimumHeight: 80 },
                ],
            },
        ],
    },
});
