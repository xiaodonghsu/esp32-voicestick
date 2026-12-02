#pragma once

#include "ble_protocol.h"

#include <Windows.h>

#include <functional>
#include <string>
#include <vector>

namespace voicestick {

// Modal dialog that edits a connected device's runtime power policy
// (dim/sleep timeouts and brightness levels) and sends it via
// power.set_policy. Values are validated against the ranges reported by
// the firmware before |on_apply| is invoked; the caller reports the RPC
// result back through ApplyResult().
class DeviceSettingsDialog {
public:
    DeviceSettingsDialog(HINSTANCE instance, HWND parent, std::string device_id, PowerPolicy policy);
    ~DeviceSettingsDialog();

    void Show();
    HWND hwnd() const { return hwnd_; }

    // Called on the UI thread with the validated policy. Keep the dialog
    // open until ApplyResult() reports the firmware response.
    std::function<void(const PowerPolicy&)> on_apply;
    // Optional: called when the user closes the dialog.
    std::function<void()> on_closed;

    void ApplyResult(bool ok, const PowerPolicy& applied, const std::string& error);

private:
    static INT_PTR CALLBACK DialogProc(HWND hwnd, UINT message, WPARAM w_param, LPARAM l_param);
    INT_PTR HandleMessage(UINT message, WPARAM w_param, LPARAM l_param);
    LPCDLGTEMPLATE BuildDialogTemplate();
    void RebuildUi();
    void DestroyControls();
    void BuildControls();
    void LoadPolicyIntoControls();
    bool CollectPolicyFromControls(PowerPolicy* out, std::string* error);
    void SetStatusText(const wchar_t* text);
    bool IsLabelControl(HWND control) const;
    int Dp(int px) const;

    HINSTANCE instance_;
    HWND parent_;
    HWND hwnd_ = nullptr;
    std::string device_id_;
    PowerPolicy policy_;
    UINT dpi_ = 96;
    bool apply_in_flight_ = false;

    HWND dim_after_edit_ = nullptr;
    HWND sleep_after_edit_ = nullptr;
    HWND disconnected_sleep_edit_ = nullptr;
    HWND active_brightness_edit_ = nullptr;
    HWND dim_brightness_edit_ = nullptr;
    HWND recording_flush_edit_ = nullptr;
    HWND status_label_ = nullptr;
    HWND apply_button_ = nullptr;
    HFONT ui_font_ = nullptr;
    std::vector<BYTE> dialog_template_;
    std::vector<HWND> all_controls_;
    std::vector<HWND> label_controls_;

    static constexpr int kClientWidth = 420;
    static constexpr int kClientHeight = 310;
    static constexpr UINT kIdDimAfterEdit = 3001;
    static constexpr UINT kIdSleepAfterEdit = 3002;
    static constexpr UINT kIdDisconnectedSleepEdit = 3003;
    static constexpr UINT kIdActiveBrightnessEdit = 3004;
    static constexpr UINT kIdDimBrightnessEdit = 3005;
    static constexpr UINT kIdApply = 3006;
    static constexpr UINT kIdClose = 3007;
    static constexpr UINT kIdRecordingFlushEdit = 3008;
};

} // namespace voicestick
