#pragma once

// While the 'OpenAmber' access point is up (no WiFi connection), http://192.168.4.1/ shows the WiFi
// setup page of the captive portal instead of the web interface. Without this the web_server answers
// '/' itself: its handler is registered before the captive portal's, and the first handler that
// accepts a request gets it, so only the OS captive portal probes reached the setup page.
#ifdef USE_CAPTIVE_PORTAL

class CaptivePortalRootHandler : public AsyncWebHandler
{
public:
    bool canHandle(AsyncWebServerRequest *request) const override
    {
        auto *portal = esphome::captive_portal::global_captive_portal;
        if (portal == nullptr || !portal->is_active() || request->method() != HTTP_GET)
            return false;
#ifdef USE_ESP32
        char url_buf[AsyncWebServerRequest::URL_BUF_SIZE];
        esphome::StringRef url = request->url_to(url_buf);
#else
        const auto &url = request->url();
#endif
        return url == "/";
    }

    void handleRequest(AsyncWebServerRequest *request) override
    {
        esphome::captive_portal::global_captive_portal->handleRequest(request);
    }
};

// Called before the web_server's setup, so this handler comes first.
static void captive_portal_root_register()
{
    static CaptivePortalRootHandler handler;
    if (esphome::web_server_base::global_web_server_base != nullptr)
        esphome::web_server_base::global_web_server_base->add_handler_without_auth(&handler);
}

#else

static void captive_portal_root_register() {}

#endif
