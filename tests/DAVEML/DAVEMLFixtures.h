// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// DAVEMLFixtures.h -- files in a temporary directory and pieces of DAVE-ML for
// the tests of Aetherion::DAVEML and of the adapters built on it.
// ------------------------------------------------------------------------------

#pragma once

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <system_error>
#include <vector>

namespace Aetherion::Serialization::DAVEMLFixtures {

    /// Written on construction, removed again on destruction. Every object has a
    /// file of its own: ctest runs several test processes at once.
    class TempFile final
    {
    public:
        TempFile(const std::string& tag, const std::string& content)
            : m_path(std::filesystem::temp_directory_path() / (std::format("_ae_test_daveml_{}_{:08x}.dml", tag, std::random_device{}())))
        {
            std::ofstream(m_path, std::ios::binary) << content;
        }
        TempFile(const TempFile&) = delete;
        TempFile& operator=(const TempFile&) = delete;
        TempFile(TempFile&&) = delete;
        TempFile& operator=(TempFile&&) = delete;
        ~TempFile()
        {
            std::error_code ec;
            std::filesystem::remove(m_path, ec);
        }
        [[nodiscard]] std::string path() const { return m_path.string(); }

    private:
        std::filesystem::path m_path;
    };

    inline std::string read(const std::string& path)
    {
        std::ifstream in(path, std::ios::binary);
        REQUIRE(in);
        return { std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>() };
    }

    inline std::string replaced(std::string text, const std::string& from, const std::string& to)
    {
        const auto at = text.find(from);
        INFO("fixture text not found: " << from);
        REQUIRE(at != std::string::npos);
        return text.replace(at, from.size(), to);
    }

    inline std::string replacedAll(std::string text, const std::string& from, const std::string& to)
    {
        std::size_t count = 0;
        for (auto at = text.find(from); at != std::string::npos; at = text.find(from, at + to.size())) {
            text.replace(at, from.size(), to);
            ++count;
        }
        REQUIRE(count > 0);
        return text;
    }

    // y = f(x) + bias, f linear on [0, 2]; one check case at x = 1 (57.29... deg).
    inline const std::string kValid = R"(<?xml version="1.0"?>
<DAVEfunc xmlns="http://daveml.org/2010/DAVEML">
  <fileHeader name="fixture"><fileVersion>7</fileVersion></fileHeader>
  <variableDef name="angle" varID="x" units="rad"><isInput/></variableDef>
  <variableDef name="bias" varID="b" units="nd" initialValue="0.5"/>
  <variableDef name="lookup" varID="f" units="nd"/>
  <variableDef name="result" varID="y" units="nd">
    <calculation><math xmlns="http://www.w3.org/1998/Math/MathML">
      <piecewise>
        <piece><apply><plus/><ci>f</ci><ci>b</ci></apply><apply><lt/><ci>x</ci><cn>10</cn></apply></piece>
        <otherwise><cn>0</cn></otherwise>
      </piecewise>
    </math></calculation>
    <isOutput/>
  </variableDef>
  <breakpointDef bpID="X" units="rad"><bpVals>0, 1, 2</bpVals></breakpointDef>
  <griddedTableDef gtID="T"><breakpointRefs><bpRef bpID="X"/></breakpointRefs>
    <dataTable>0, 10, 30</dataTable></griddedTableDef>
  <function name="F"><independentVarRef varID="x" extrapolate="neither"/><dependentVarRef varID="f"/>
    <functionDefn><griddedTableRef gtID="T"/></functionDefn></function>
  <checkData><staticShot name="one">
    <checkInputs><signal><signalName>angle</signalName><signalUnits>deg</signalUnits>
      <signalValue>57.29577951308232</signalValue></signal></checkInputs>
    <internalValues><signal><varID>f</varID><signalValue>10</signalValue></signal></internalValues>
    <checkOutputs><signal><signalName>result</signalName><signalUnits>nd</signalUnits>
      <signalValue>10.5</signalValue><tol>1e-9</tol></signal></checkOutputs>
  </staticShot></checkData>
</DAVEfunc>
)";

    inline std::string input(const std::string& id)
    {
        return std::format(R"(<variableDef name="{0}" varID="{0}" units="nd"><isInput/></variableDef>)", id);
    }
    inline std::string calculated(const std::string& id, const std::string& math)
    {
        return std::format(R"(<variableDef name="{0}" varID="{0}" units="nd"><calculation><math>{1}</math></calculation></variableDef>)", id, math);
    }
    inline std::string binary(const std::string& op, const std::string& a, const std::string& b)
    {
        return std::format("<apply><{}/>{}{}</apply>", op, a, b);
    }
    inline std::string ci(const std::string& id) { return "<ci>" + id + "</ci>"; }

    inline std::string joined(const std::vector<std::string>& parts)
    {
        std::string out;
        for (const auto& p : parts) out += p + "\n";
        return out;
    }

} // namespace Aetherion::Serialization::DAVEMLFixtures
