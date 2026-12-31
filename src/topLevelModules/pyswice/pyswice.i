/*
 ISC License

 Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

 Permission to use, copy, modify, and/or distribute this software for any
 purpose with or without fee is hereby granted, provided that the above
 copyright notice and this permission notice appear in all copies.

 THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

 */


%module pyswice

%include "architecture/utilities/bskException.swg"
%default_bsk_exception();

%{
    #include "SpiceUsr.h"
    #include "SpiceZpr.h"
    #include <cstddef>
    #include <string>
    #include <vector>
%}

%ignore illumg_c;
%ignore prefix_c;
%ignore ekucei_c;
%ignore ekuced_c;
%include "carrays.i"
%include "cstring.i"
%include "typemaps.i"

typedef const char ConstSpiceChar;
typedef double SpiceDouble;
typedef const double ConstSpiceDouble;
typedef int SpiceBoolean;
typedef const int ConstSpiceBoolean;

%define SPICEINT(spicetype)
%typemap(in) spicetype {
    $1 = (spicetype)PyLong_AsLong($input);
}
%typemap(out) spicetype {
    $result = PyLong_FromLong($1);
}
%enddef

SPICEINT(SpiceInt)
SPICEINT(ConstSpiceInt)

%array_functions(double, doubleArray);
%array_functions(SpiceInt, spiceIntArray);
%array_functions(SpiceBoolean, spiceBoolArray);

%define SPICE2DARRAYMAP(spicetype)
%typemap(in) spicetype [ANY][ANY] {
    void *dataPtr;
    SWIG_ConvertPtr($input, &dataPtr, $descriptor(spicetype *), 0 |  0);
    spicetype **actData = (spicetype**) dataPtr;
    $1 = (spicetype (*)[$1_dim1]) actData;
}
%typemap(in) spicetype [][ANY] {
    void *dataPtr;
    SWIG_ConvertPtr($input, &dataPtr, $descriptor(spicetype *), 0 |  0);
    spicetype **actData = (spicetype**) dataPtr;
    $1 = (spicetype (*)[$1_dim0]) actData;
}
%enddef

SPICE2DARRAYMAP(ConstSpiceDouble)
SPICE2DARRAYMAP(SpiceDouble)
SPICE2DARRAYMAP(ConstSpiceInt)
SPICE2DARRAYMAP(SpiceInt)


%cstring_bounded_mutable(SpiceChar *utcstr, 1024);

%include "SpiceZpr.h"

%include "std_string.i"
%include "architecture/utilities/spiceEpoch.ih"
%include "std_vector.i"
%template() std::vector<std::string>;
%template() std::vector<double>;

// Keep the one-shot query in the caller's pyswice pool. CSPICE normally
// terminates the process on errors such as an epoch outside SPK coverage.
%inline %{
std::vector<double> _planetState(const std::string& target,
                                 const std::string& time,
                                 const std::string& frame,
                                 const std::string& observer,
                                 const std::vector<std::string>& kernels,
                                 bool trySingleSpk = false)
{
    std::vector<double> state(6);  // [km, km/s]
    SpiceDouble et = 0.0;  // [s]
    SpiceDouble lightTime = 0.0;  // [s]
    SpiceChar previous[32]{};
    SpiceChar action[] = "RETURN";
    SpiceChar error[256]{};
    erract_c("GET", sizeof(previous), previous);
    erract_c("SET", 0, action);

    // Furnish even a previously loaded file to give it the requested
    // priority. Each unload removes only the most recent matching entry.
    std::size_t loaded = 0;
    for (const auto& kernel : kernels) {
        SpiceInt before = 0;
        ktotal_c("ALL", &before);
        furnsh_c(kernel.c_str());
        if (failed_c()) {
            getmsg_c("SHORT", sizeof(error), error);
            reset_c();
            // A failed meta-kernel may already own several furnished files.
            SpiceInt after = 0;
            ktotal_c("ALL", &after);
            if (after > before) {
                ++loaded;
            }
            break;
        }
        ++loaded;
    }
    if (!error[0]) {
        str2et_c(time.c_str(), &et);
        // A legacy supplemental SPK may need a planetary ephemeris. Do not
        // print a SPICE error for a successful query that needs this retry.
        SpiceChar previousPrint[256]{};
        SpiceChar silent[] = "NONE";
        if (trySingleSpk && !failed_c()) {
            errprt_c("GET", sizeof(previousPrint), previousPrint);
            errprt_c("SET", 0, silent);
        }
        spkezr_c(target.c_str(), et, frame.c_str(), "NONE", observer.c_str(), state.data(), &lightTime);
        if (failed_c()) {
            getmsg_c("SHORT", sizeof(error), error);
            reset_c();
        }
        if (previousPrint[0]) {
            errprt_c("SET", 0, previousPrint);
        }
    }
    while (loaded > 0) {
        unload_c(kernels[--loaded].c_str());
        if (failed_c()) {
            if (!error[0]) {
                getmsg_c("SHORT", sizeof(error), error);
            }
            reset_c();
        }
    }
    erract_c("SET", 0, previous);
    if (trySingleSpk && std::string(error) == "SPICE(SPKINSUFFDATA)") {
        return {};
    }
    if (error[0]) {
        throw BasiliskError("SPICE state of '" + target + "' relative to '" + observer + "' failed with " + error);
    }
    return state;
}
%}
