// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

// SD Card Check: the window on Linux (GTK 3).
#include <gtk/gtk.h>

#include "check.h"

#include <iterator>
#include <thread>

namespace {

GtkWidget *win, *port_c, *refresh, *time_c, *start, *bar, *line, *verdict, *details, *copy;
std::vector<PortInfo> ports;
std::thread worker;
std::atomic<bool> cancel{ false };
bool running = false, closing = false;
std::string report;
const int kMinutes[] = { 1, 2, 5, 15 };

void find_ports()
{
    ports = list_ports();
    auto *c = GTK_COMBO_BOX_TEXT(port_c);
    gtk_combo_box_text_remove_all(c);
    for (const auto &p : ports)
        gtk_combo_box_text_append_text(c, p.label.c_str());
    if (ports.empty())
        gtk_combo_box_text_append_text(c, "No board found: plug it in by USB, then Refresh");
    gtk_combo_box_set_active(GTK_COMBO_BOX(port_c), 0);
    gtk_widget_set_sensitive(start, !ports.empty());
}

void set_running(bool on)
{
    running = on;
    for (GtkWidget *w : { port_c, refresh, time_c })
        gtk_widget_set_sensitive(w, !on);
    gtk_button_set_label(GTK_BUTTON(start), on ? "Stop" : "Test the card");
    gtk_widget_set_sensitive(start, TRUE);
    gtk_widget_set_sensitive(copy, !on && !report.empty());
}

void set_details(const std::string &s) { gtk_text_buffer_set_text(gtk_text_view_get_buffer(GTK_TEXT_VIEW(details)), s.c_str(), -1); }

gboolean on_progress(gpointer p)
{
    std::unique_ptr<Progress> g(static_cast<Progress *>(p));
    gtk_progress_bar_set_fraction(GTK_PROGRESS_BAR(bar), g->fraction);
    gtk_label_set_text(GTK_LABEL(line), g->text.c_str());
    return G_SOURCE_REMOVE;
}

gboolean on_done(gpointer p)
{
    static const char *const word[] = { "", "Good", "Borderline", "Bad" }, *const colour[] = { "#000", "#107c10", "#9d5d00", "#c42b1c" };
    std::unique_ptr<Result> r(static_cast<Result *>(p));
    worker.join();
    report = r->report();
    char *m = g_markup_printf_escaped("<span size='xx-large' weight='bold' foreground='%s'>%s</span>", colour[int(r->verdict)], word[int(r->verdict)]);
    gtk_label_set_markup(GTK_LABEL(verdict), m);
    g_free(m);
    gtk_label_set_text(GTK_LABEL(line), r->headline.c_str());
    set_details(report.substr(report.find('\n') + 1));     // the verdict is above it already
    gtk_progress_bar_set_fraction(GTK_PROGRESS_BAR(bar), r->verdict == Verdict::None ? 0 : 1);
    set_running(false);
    if (closing)
        gtk_widget_destroy(win);
    return G_SOURCE_REMOVE;
}

void on_start(GtkButton *, gpointer)
{
    if (running) {
        cancel = true;
        gtk_widget_set_sensitive(start, FALSE);
        return;
    }
    int p = gtk_combo_box_get_active(GTK_COMBO_BOX(port_c)), t = gtk_combo_box_get_active(GTK_COMBO_BOX(time_c));
    if (p < 0 || size_t(p) >= ports.size() || t < 0)
        return;
    cancel = false;
    report.clear();
    gtk_label_set_text(GTK_LABEL(verdict), "");
    set_details("");
    set_running(true);
    worker = std::thread([path = ports[size_t(p)].path, seconds = kMinutes[t] * 60] {
        auto *r = new Result;
        try {
            auto link = open_port(path);
            *r = run_check(*link, seconds, [](const Progress &g) { g_idle_add(on_progress, new Progress(g)); }, cancel);
        } catch (const LinkError &e) {
            r->headline = e.what();
        }
        g_idle_add(on_done, r);
    });
}

void on_copy(GtkButton *, gpointer) { gtk_clipboard_set_text(gtk_clipboard_get(GDK_SELECTION_CLIPBOARD), report.c_str(), -1); }

gboolean on_close(GtkWidget *, GdkEvent *, gpointer)
{
    if (!running)
        return FALSE;
    closing = cancel = true;                // the test data is cleared off the board first
    gtk_widget_set_sensitive(start, FALSE);
    return TRUE;
}

GtkWidget *label(const char *s)
{
    GtkWidget *l = gtk_label_new(s);
    gtk_label_set_xalign(GTK_LABEL(l), 0);
    gtk_label_set_line_wrap(GTK_LABEL(l), TRUE);
    return l;
}

} // namespace

int main(int argc, char **argv)
{
    gtk_init(&argc, &argv);
    win = gtk_window_new(GTK_WINDOW_TOPLEVEL);
    gtk_window_set_title(GTK_WINDOW(win), "SD Card Check");
    gtk_window_set_default_size(GTK_WINDOW(win), 560, 500);
    gtk_container_set_border_width(GTK_CONTAINER(win), 14);

    GtkWidget *g = gtk_grid_new();
    gtk_grid_set_row_spacing(GTK_GRID(g), 10);
    gtk_grid_set_column_spacing(GTK_GRID(g), 10);
    gtk_container_add(GTK_CONTAINER(win), g);

    port_c = gtk_combo_box_text_new();
    gtk_widget_set_hexpand(port_c, TRUE);
    refresh = gtk_button_new_with_label("Refresh");
    time_c = gtk_combo_box_text_new();
    gtk_widget_set_halign(time_c, GTK_ALIGN_START);
    for (int m : kMinutes)
        gtk_combo_box_text_append_text(GTK_COMBO_BOX_TEXT(time_c), (std::to_string(m) + (m == 1 ? " minute" : " minutes")).c_str());
    gtk_combo_box_set_active(GTK_COMBO_BOX(time_c), 1);
    start = gtk_button_new_with_label("Test the card");
    bar = gtk_progress_bar_new();
    line = label("Put the card in the board, connect the board by USB and close your sender.");
    verdict = label("");
    details = gtk_text_view_new();
    gtk_text_view_set_editable(GTK_TEXT_VIEW(details), FALSE);
    gtk_text_view_set_cursor_visible(GTK_TEXT_VIEW(details), FALSE);
    gtk_text_view_set_wrap_mode(GTK_TEXT_VIEW(details), GTK_WRAP_WORD);
    gtk_text_view_set_left_margin(GTK_TEXT_VIEW(details), 6);
    gtk_text_view_set_top_margin(GTK_TEXT_VIEW(details), 6);
    GtkWidget *scroll = gtk_scrolled_window_new(nullptr, nullptr);
    gtk_scrolled_window_set_shadow_type(GTK_SCROLLED_WINDOW(scroll), GTK_SHADOW_IN);
    gtk_container_add(GTK_CONTAINER(scroll), details);
    gtk_widget_set_vexpand(scroll, TRUE);
    GtkWidget *note = label("Nothing moves. The last job sent to the board is wiped; your own files on the card aren't touched.");
    copy = gtk_button_new_with_label("Copy result");
    gtk_widget_set_sensitive(copy, FALSE);
    gtk_widget_set_valign(copy, GTK_ALIGN_CENTER);

    gtk_grid_attach(GTK_GRID(g), label("Board"), 0, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(g), port_c, 1, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(g), refresh, 2, 0, 1, 1);
    gtk_grid_attach(GTK_GRID(g), label("Time"), 0, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(g), time_c, 1, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(g), start, 2, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(g), bar, 0, 2, 3, 1);
    gtk_grid_attach(GTK_GRID(g), line, 0, 3, 3, 1);
    gtk_grid_attach(GTK_GRID(g), verdict, 0, 4, 3, 1);
    gtk_grid_attach(GTK_GRID(g), scroll, 0, 5, 3, 1);
    gtk_grid_attach(GTK_GRID(g), note, 0, 6, 2, 1);
    gtk_grid_attach(GTK_GRID(g), copy, 2, 6, 1, 1);

    g_signal_connect(refresh, "clicked", G_CALLBACK(+[](GtkButton *, gpointer) { find_ports(); }), nullptr);
    g_signal_connect(start, "clicked", G_CALLBACK(on_start), nullptr);
    g_signal_connect(copy, "clicked", G_CALLBACK(on_copy), nullptr);
    g_signal_connect(win, "delete-event", G_CALLBACK(on_close), nullptr);
    g_signal_connect(win, "destroy", G_CALLBACK(gtk_main_quit), nullptr);
    find_ports();
    gtk_widget_show_all(win);
    gtk_main();
    if (worker.joinable())
        worker.join();
    return 0;
}
