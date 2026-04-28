/**
 * Project:      Open Vehicle Monitor System
 * Module:       VW e-Golf Webserver
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include <sdkconfig.h>
#ifdef CONFIG_OVMS_COMP_WEBSERVER

#include <stdio.h>
#include <string>
#include "ovms_config.h"
#include "ovms_webserver.h"
#include "vehicle_vwegolf.h"

using namespace std;

/**
 * WebInit: register pages
 */
void OvmsVehicleVWeGolf::WebInit()
{
    MyWebServer.RegisterPage("/xvg/features", "Features", WebCfgFeatures, PageMenu_Vehicle, PageAuth_Cookie);
}

/**
 * WebDeInit: deregister pages
 */
void OvmsVehicleVWeGolf::WebDeInit()
{
    MyWebServer.DeregisterPage("/xvg/features");
}

/**
 * WebCfgFeatures: configure general parameters (URL /xvg/features)
 */
void OvmsVehicleVWeGolf::WebCfgFeatures(PageEntry_t& p, PageContext_t& c)
{
    auto lock = MyConfig.Lock();
    std::string error;
    std::string refresh_interval;

    if (c.method == "POST") {
        refresh_interval = c.getvar("refresh_interval");

        // validate:
        if (!refresh_interval.empty()) {
            int n = atoi(refresh_interval.c_str());
            if (n != 0 && n < 60)
                error += "<li data-input=\"refresh_interval\">Refresh interval must be 0 (disabled) or at least 60 seconds</li>";
        }

        if (error == "") {
            MyConfig.SetParamValue("xvg", "refresh-interval", refresh_interval);

            c.head(200);
            c.alert("success", "<p class=\"lead\">VW e-Golf configuration saved.</p>");
            MyWebServer.OutputHome(p, c);
            c.done();
            return;
        }

        error = "<p class=\"lead\">Error!</p><ul class=\"errorlist\">" + error + "</ul>";
        c.head(400);
        c.alert("danger", error.c_str());
    }
    else {
        refresh_interval = MyConfig.GetParamValue("xvg", "refresh-interval", "0");
        c.head(200);
    }

    // generate form:
    c.panel_start("primary", "VW e-Golf feature configuration");
    c.form_start(p.uri);

    c.fieldset_start("Passive metric refresh");
    c.input("number", "Refresh interval", "refresh_interval", refresh_interval.c_str(), "Default: 0 (disabled)",
        "<p>How often (in seconds) to briefly wake the comfort CAN bus while parked to update metrics"
        " (SoC, range, temperatures, doors, lock state). Set 0 to disable.</p>"
        "<p>Recommended: 1800 (30 min). Minimum: 60. Each refresh wakes the bus for ~10&ndash;30 s.</p>",
        "min=\"0\" step=\"60\"", "s");
    c.fieldset_end();

    c.print("<hr>");
    c.input_button("default", "Save");
    c.form_end();
    c.panel_end();
    c.done();
}

#endif  // CONFIG_OVMS_COMP_WEBSERVER
