#include "device_settings_dialog.h"
#include "dpi_util.h"

#include <algorithm>
#include <cstdint>
#include <utility>

namespace voicestick {

namespace {

std::wstring Utf16(std::string_view text) {
    if (text.empty()) return {};
    const int len = MultiByteToWideChar(CP_UTF8, 0, text.data(),
                                        static_cast<int>(text.size()), nullptr, 0);
    if (len <= 0) return {};
    std::wstring wide(static_cast<std::size_t>(len), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()),
                        wide.data(), len);
    return wide;
}

std::string Utf8(const std::wstring& text) {
    if (text.empty()) return {};
    const int len = WideCharToMultiByte(CP_UTF8, 0, text.data(),
                                        static_cast<int>(text.size()), nullptr, 0, nullptr, nullptr);
    if (len <= 0) return {};
    std::string out(static_cast<std::size_t>(len), '\0');
    WideCharToMultiByte(CP_UTF8, 0, text.data(), static_cast<int>(text.size()),
                        out.data(), len, nullptr, nullptr);
    return out;
}

void AlignDialogData(std::vector<BYTE>* buffer, std::size_t alignment) {
    while (buffer->size() % alignment != 0) buffer->push_back(0);
}

void AppendDialogData(std::vector<BYTE>* buffer, const void* data, std::size_t size) {
    const auto* bytes = static_cast<const BYTE*>(data);
    buffer->insert(buffer->end(), bytes, bytes + size);
}

void AppendDialogWord(std::vector<BYTE>* buffer, WORD value) {
    AppendDialogData(buffer, &value, sizeof(value));
}

void AppendDialogWideString(std::vector<BYTE>* buffer, const wchar_t* text) {
    while (*text) {
        AppendDialogWord(buffer, static_cast<WORD>(*text));
        ++text;
    }
    AppendDialogWord(buffer, 0);
}

std::wstring GetEditText(HWND hwnd) {
    const int len = GetWindowTextLengthW(hwnd);
    if (len <= 0) return {};
    std::wstring text(static_cast<std::size_t>(len) + 1, L'\0');
    GetWindowTextW(hwnd, text.data(), len + 1);
    text.resize(static_cast<std::size_t>(len));
    return text;
}

HWND CreateLabel(HWND parent, const wchar_t* text, int x, int y, int w, int h, HINSTANCE inst) {
    return CreateWindowExW(0, L"STATIC", text, WS_CHILD | WS_VISIBLE | SS_RIGHT,
                           x, y, w, h, parent, nullptr, inst, nullptr);
}

HWND CreateLeftLabel(HWND parent, const wchar_t* text, int x, int y, int w, int h, HINSTANCE inst) {
    return CreateWindowExW(0, L"STATIC", text, WS_CHILD | WS_VISIBLE | SS_LEFT,
                           x, y, w, h, parent, nullptr, inst, nullptr);
}

HWND CreateEdit(HWND parent, int x, int y, int w, int h, UINT id, HINSTANCE inst) {
    return CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", L"",
                           WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL | ES_NUMBER,
                           x, y, w, h, parent, reinterpret_cast<HMENU>(static_cast<UINT_PTR>(id)),
                           inst, nullptr);
}

HWND CreateButton(HWND parent, const wchar_t* text, int x, int y, int w, int h,
                  UINT id, HINSTANCE inst) {
    return CreateWindowExW(0, L"BUTTON", text, WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                           x, y, w, h, parent,
                           reinterpret_cast<HMENU>(static_cast<UINT_PTR>(id)), inst, nullptr);
}

bool ParseEditUnsigned(HWND edit, std::uint32_t* out) {
    const auto text = GetEditText(edit);
    if (text.empty()) return false;
    unsigned long long value = 0;
    for (wchar_t ch : text) {
        if (ch < L'0' || ch > L'9') return false;
        if (value > 0xFFFFFFFFULL / 10) return false;
        value = value * 10 + static_cast<unsigned long long>(ch - L'0');
        if (value > 0xFFFFFFFFULL) return false;
    }
    *out = static_cast<std::uint32_t>(value);
    return true;
}

std::wstring RangeHint(const PowerPolicyRange& range, const wchar_t* extra) {
    auto text = std::to_wstring(range.min_value) + L"-" + std::to_wstring(range.max_value);
    if (extra && *extra) text += extra;
    return text;
}

} // namespace

DeviceSettingsDialog::DeviceSettingsDialog(HINSTANCE instance, HWND parent,
                                           std::string device_id, PowerPolicy policy)
    : instance_(instance), parent_(parent), device_id_(std::move(device_id)),
      policy_(policy) {}

DeviceSettingsDialog::~DeviceSettingsDialog() {
    if (hwnd_) DestroyWindow(hwnd_);
    if (ui_font_) {
        DeleteObject(ui_font_);
        ui_font_ = nullptr;
    }
}

void DeviceSettingsDialog::Show() {
    DialogBoxIndirectParamW(instance_, BuildDialogTemplate(), parent_,
                            DeviceSettingsDialog::DialogProc, reinterpret_cast<LPARAM>(this));
}

INT_PTR CALLBACK DeviceSettingsDialog::DialogProc(HWND hwnd, UINT message,
                                                  WPARAM w_param, LPARAM l_param) {
    auto* dialog = reinterpret_cast<DeviceSettingsDialog*>(GetWindowLongPtrW(hwnd, DWLP_USER));
    if (message == WM_INITDIALOG) {
        dialog = reinterpret_cast<DeviceSettingsDialog*>(l_param);
        SetWindowLongPtrW(hwnd, DWLP_USER, reinterpret_cast<LONG_PTR>(dialog));
        dialog->hwnd_ = hwnd;
        dialog->dpi_ = GetDpiForHwnd(hwnd);

        dialog->RebuildUi();

        RECT window_rect{};
        GetWindowRect(hwnd, &window_rect);
        const int window_width = window_rect.right - window_rect.left;
        const int window_height = window_rect.bottom - window_rect.top;
        RECT work_area = GetWorkAreaForWindow(hwnd);
        const int x = work_area.left + ((work_area.right - work_area.left) - window_width) / 2;
        const int y = work_area.top + ((work_area.bottom - work_area.top) - window_height) / 2;
        SetWindowPos(hwnd, nullptr, x, y, 0, 0, SWP_NOSIZE | SWP_NOZORDER);
        return TRUE;
    }
    return dialog ? dialog->HandleMessage(message, w_param, l_param) : FALSE;
}

INT_PTR DeviceSettingsDialog::HandleMessage(UINT message, WPARAM w_param, LPARAM l_param) {
    switch (message) {
    case WM_COMMAND:
        switch (LOWORD(w_param)) {
        case kIdApply: {
            if (apply_in_flight_) return TRUE;
            PowerPolicy updated = policy_;
            std::string error;
            if (!CollectPolicyFromControls(&updated, &error)) {
                MessageBoxW(hwnd_, Utf16(error).c_str(), L"设备设置无效",
                            MB_ICONERROR | MB_OK);
                return TRUE;
            }
            apply_in_flight_ = true;
            EnableWindow(apply_button_, FALSE);
            SetWindowTextW(apply_button_, L"应用中...");
            SetStatusText(L"正在应用到设备...");
            if (on_apply) on_apply(updated);
            return TRUE;
        }
        case kIdClose:
            EndDialog(hwnd_, IDCANCEL);
            return TRUE;
        }
        break;
    case WM_CLOSE:
        EndDialog(hwnd_, IDCANCEL);
        return TRUE;
    case WM_DPICHANGED: {
        UINT new_dpi = HIWORD(w_param);
        if (new_dpi != 0 && new_dpi != dpi_) {
            dpi_ = new_dpi;
            auto* rect = reinterpret_cast<const RECT*>(l_param);
            SetWindowPos(hwnd_, nullptr, rect->left, rect->top,
                         rect->right - rect->left, rect->bottom - rect->top,
                         SWP_NOZORDER | SWP_NOACTIVATE);
            RebuildUi();
        }
        return TRUE;
    }
    case WM_CTLCOLORSTATIC: {
        const auto control = reinterpret_cast<HWND>(l_param);
        if (IsLabelControl(control)) {
            auto dc = reinterpret_cast<HDC>(w_param);
            SetBkMode(dc, TRANSPARENT);
            return reinterpret_cast<INT_PTR>(GetSysColorBrush(COLOR_BTNFACE));
        }
        break;
    }
    case WM_DESTROY:
        hwnd_ = nullptr;
        dim_after_edit_ = nullptr;
        sleep_after_edit_ = nullptr;
        disconnected_sleep_edit_ = nullptr;
        active_brightness_edit_ = nullptr;
        dim_brightness_edit_ = nullptr;
        recording_flush_edit_ = nullptr;
        status_label_ = nullptr;
        apply_button_ = nullptr;
        all_controls_.clear();
        label_controls_.clear();
        if (on_closed) on_closed();
        return TRUE;
    default:
        break;
    }
    return FALSE;
}

LPCDLGTEMPLATE DeviceSettingsDialog::BuildDialogTemplate() {
    dialog_template_.clear();
    AlignDialogData(&dialog_template_, 4);

    DLGTEMPLATE dialog_template{};
    dialog_template.style = WS_POPUP | WS_CAPTION | WS_SYSMENU | DS_MODALFRAME | DS_SETFONT;
    dialog_template.dwExtendedStyle = WS_EX_DLGMODALFRAME | WS_EX_WINDOWEDGE;
    dialog_template.cdit = 0;
    dialog_template.x = 0;
    dialog_template.y = 0;
    dialog_template.cx = 300;
    dialog_template.cy = 210;

    AppendDialogData(&dialog_template_, &dialog_template, sizeof(dialog_template));
    AppendDialogWord(&dialog_template_, 0);
    AppendDialogWord(&dialog_template_, 0);
    AppendDialogWideString(&dialog_template_,
                           (L"设备设置 - VS-" + Utf16(device_id_)).c_str());
    AppendDialogWord(&dialog_template_, 9);
    AppendDialogWideString(&dialog_template_, L"Microsoft YaHei UI");
    return reinterpret_cast<LPCDLGTEMPLATE>(dialog_template_.data());
}

void DeviceSettingsDialog::RebuildUi() {
    DestroyControls();

    const DWORD style = static_cast<DWORD>(GetWindowLongPtrW(hwnd_, GWL_STYLE));
    const DWORD ex_style = static_cast<DWORD>(GetWindowLongPtrW(hwnd_, GWL_EXSTYLE));
    RECT desired{0, 0, Dp(kClientWidth), Dp(kClientHeight)};
    AdjustWindowRectExForDpi(&desired, style, FALSE, ex_style, dpi_);
    SetWindowPos(hwnd_, nullptr, 0, 0, desired.right - desired.left,
                 desired.bottom - desired.top, SWP_NOMOVE | SWP_NOZORDER);

    BuildControls();
    LoadPolicyIntoControls();
}

void DeviceSettingsDialog::DestroyControls() {
    for (HWND control : all_controls_) {
        if (control && IsWindow(control)) DestroyWindow(control);
    }
    all_controls_.clear();
    label_controls_.clear();
    dim_after_edit_ = nullptr;
    sleep_after_edit_ = nullptr;
    disconnected_sleep_edit_ = nullptr;
    active_brightness_edit_ = nullptr;
    dim_brightness_edit_ = nullptr;
    recording_flush_edit_ = nullptr;
    status_label_ = nullptr;
    apply_button_ = nullptr;
    if (ui_font_) {
        DeleteObject(ui_font_);
        ui_font_ = nullptr;
    }
}

void DeviceSettingsDialog::BuildControls() {
    ui_font_ = CreateUiFont(dpi_);
    const HFONT font = ui_font_;

    auto remember = [&](HWND control) {
        if (control) all_controls_.push_back(control);
        return control;
    };
    auto remember_label = [&](HWND control) {
        if (control) label_controls_.push_back(control);
        return remember(control);
    };

    const int label_w = Dp(180);
    const int hint_w = Dp(146);
    const int ctrl_x = Dp(188);
    const int ctrl_w = Dp(70);
    const int hint_x = Dp(264);
    const int row_h = Dp(30);
    int y = Dp(20);

    remember_label(CreateLabel(hwnd_, L"屏幕变暗（秒）：", Dp(10), y + Dp(3), label_w,
                                Dp(20), instance_));
    dim_after_edit_ = remember(CreateEdit(hwnd_, ctrl_x, y, ctrl_w, Dp(24),
                                          kIdDimAfterEdit, instance_));
    remember_label(CreateLeftLabel(hwnd_,
                                   RangeHint(policy_.dim_after_s_range, L"，0 = 不变暗").c_str(),
                                   hint_x, y + Dp(5), hint_w, Dp(20), instance_));
    y += row_h + Dp(6);

    remember_label(CreateLabel(hwnd_, L"睡眠时间（秒）：", Dp(10), y + Dp(3), label_w,
                                Dp(20), instance_));
    sleep_after_edit_ = remember(CreateEdit(hwnd_, ctrl_x, y, ctrl_w, Dp(24),
                                            kIdSleepAfterEdit, instance_));
    remember_label(CreateLeftLabel(hwnd_, RangeHint(policy_.sleep_after_s_range, L"").c_str(),
                                   hint_x, y + Dp(5), hint_w, Dp(20), instance_));
    y += row_h + Dp(6);

    remember_label(CreateLabel(hwnd_, L"断连睡眠（秒）：", Dp(10), y + Dp(3), label_w,
                                Dp(20), instance_));
    disconnected_sleep_edit_ = remember(CreateEdit(hwnd_, ctrl_x, y, ctrl_w, Dp(24),
                                                   kIdDisconnectedSleepEdit, instance_));
    remember_label(CreateLeftLabel(
        hwnd_, RangeHint(policy_.disconnected_sleep_after_s_range, L"").c_str(),
        hint_x, y + Dp(5), hint_w, Dp(20), instance_));
    y += row_h + Dp(6);

    remember_label(CreateLabel(hwnd_, L"常亮亮度：", Dp(10), y + Dp(3), label_w,
                                Dp(20), instance_));
    active_brightness_edit_ = remember(CreateEdit(hwnd_, ctrl_x, y, ctrl_w, Dp(24),
                                                  kIdActiveBrightnessEdit, instance_));
    remember_label(CreateLeftLabel(hwnd_, RangeHint(policy_.active_brightness_range, L"").c_str(),
                                   hint_x, y + Dp(5), hint_w, Dp(20), instance_));
    y += row_h + Dp(6);

    remember_label(CreateLabel(hwnd_, L"变暗亮度：", Dp(10), y + Dp(3), label_w,
                                Dp(20), instance_));
    dim_brightness_edit_ = remember(CreateEdit(hwnd_, ctrl_x, y, ctrl_w, Dp(24),
                                               kIdDimBrightnessEdit, instance_));
    remember_label(CreateLeftLabel(
        hwnd_, RangeHint(policy_.dim_brightness_range, L"，0 = 熄屏").c_str(),
        hint_x, y + Dp(5), hint_w, Dp(20), instance_));
    y += row_h + Dp(6);

    remember_label(CreateLabel(hwnd_, L"录音落盘倒计时（秒）：", Dp(10), y + Dp(3), label_w,
                                Dp(20), instance_));
    recording_flush_edit_ = remember(CreateEdit(hwnd_, ctrl_x, y, ctrl_w, Dp(24),
                                                kIdRecordingFlushEdit, instance_));
    remember_label(CreateLeftLabel(
        hwnd_, RangeHint(policy_.recording_flush_after_s_range, L"，0 = 立即").c_str(),
        hint_x, y + Dp(5), hint_w, Dp(20), instance_));
    y += row_h + Dp(10);

    status_label_ = remember_label(CreateLeftLabel(hwnd_, L"", Dp(10), y,
                                                   kClientWidth - Dp(20), Dp(20), instance_));
    y += Dp(30);

    const int btn_w = Dp(80);
    const int btn_h = Dp(30);
    apply_button_ = remember(CreateButton(hwnd_, L"应用",
                                          Dp(kClientWidth - 200), y, btn_w, btn_h,
                                          kIdApply, instance_));
    remember(CreateButton(hwnd_, L"关闭", Dp(kClientWidth - 105), y, btn_w, btn_h,
                          kIdClose, instance_));

    for (HWND control : all_controls_) {
        SendMessageW(control, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
    }
}

void DeviceSettingsDialog::LoadPolicyIntoControls() {
    SetWindowTextW(dim_after_edit_, std::to_wstring(policy_.dim_after_s).c_str());
    SetWindowTextW(sleep_after_edit_, std::to_wstring(policy_.sleep_after_s).c_str());
    SetWindowTextW(disconnected_sleep_edit_,
                   std::to_wstring(policy_.disconnected_sleep_after_s).c_str());
    SetWindowTextW(active_brightness_edit_, std::to_wstring(policy_.active_brightness).c_str());
    SetWindowTextW(dim_brightness_edit_, std::to_wstring(policy_.dim_brightness).c_str());
    SetWindowTextW(recording_flush_edit_, std::to_wstring(policy_.recording_flush_after_s).c_str());
}

bool DeviceSettingsDialog::CollectPolicyFromControls(PowerPolicy* out, std::string* error) {
    struct Field {
        HWND edit;
        const wchar_t* name;
        PowerPolicyRange range;
        std::uint32_t PowerPolicy::*member;
    };
    const Field fields[] = {
        {dim_after_edit_, L"屏幕变暗时间", policy_.dim_after_s_range, &PowerPolicy::dim_after_s},
        {sleep_after_edit_, L"睡眠时间", policy_.sleep_after_s_range, &PowerPolicy::sleep_after_s},
        {disconnected_sleep_edit_, L"断连睡眠时间",
         policy_.disconnected_sleep_after_s_range, &PowerPolicy::disconnected_sleep_after_s},
        {active_brightness_edit_, L"常亮亮度",
         policy_.active_brightness_range, &PowerPolicy::active_brightness},
        {dim_brightness_edit_, L"变暗亮度",
         policy_.dim_brightness_range, &PowerPolicy::dim_brightness},
        {recording_flush_edit_, L"录音落盘倒计时",
         policy_.recording_flush_after_s_range, &PowerPolicy::recording_flush_after_s},
    };
    for (const auto& field : fields) {
        std::uint32_t value = 0;
        if (!ParseEditUnsigned(field.edit, &value)) {
            *error = "「" + Utf8(field.name) + "」需要输入一个整数。";
            return false;
        }
        if (value < field.range.min_value || value > field.range.max_value) {
            *error = "「" + Utf8(field.name) + "」必须在 " +
                     std::to_string(field.range.min_value) + " 到 " +
                     std::to_string(field.range.max_value) + " 之间。";
            return false;
        }
        out->*field.member = value;
    }
    return true;
}

void DeviceSettingsDialog::ApplyResult(bool ok, const PowerPolicy& applied, const std::string& error) {
    if (!hwnd_) return;
    apply_in_flight_ = false;
    if (apply_button_) {
        EnableWindow(apply_button_, TRUE);
        SetWindowTextW(apply_button_, L"应用");
    }
    if (ok) {
        policy_ = applied;
        LoadPolicyIntoControls();
        SetStatusText(L"设置已应用到设备。");
    } else {
        SetStatusText((L"应用失败：" + Utf16(error)).c_str());
    }
}

void DeviceSettingsDialog::SetStatusText(const wchar_t* text) {
    if (status_label_) SetWindowTextW(status_label_, text);
}

bool DeviceSettingsDialog::IsLabelControl(HWND control) const {
    return std::find(label_controls_.begin(), label_controls_.end(), control) !=
           label_controls_.end();
}

int DeviceSettingsDialog::Dp(int px) const {
    return voicestick::ScalePx(px, dpi_);
}

} // namespace voicestick
