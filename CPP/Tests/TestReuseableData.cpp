#include <gtest/gtest.h>
#include "clipper2/clipper.h"
#include <string>
using namespace Clipper2Lib;

namespace {

  struct ReuseInput {
    Paths64 subject, subject_open, clip;
  };

  Paths64 WithZ(Paths64 paths, int64_t first_z)
  {
#ifdef USINGZ
    for (Path64& path : paths)
      for (Point64& pt : path) pt.z = first_z++;
#else
    (void)first_z;
#endif
    return paths;
  }

  ReuseInput MakeReuseInput()
  {
    return {
      WithZ({ MakePath({ 0,0, 100,0, 100,100, 0,100 }), MakePath({ 50,50, 150,50, 150,150, 50,150 }),
        MakePath({ 20,120, 130,-20, 140,60 }), MakePath({ 200,0, 300,0, 300,100, 200,100 }),
        MakePath({ 210,10, 290,10, 290,90, 210,90 }), MakePath({ 220,20, 280,20, 280,80, 220,80 }) }, 1),
      WithZ({ MakePath({ -10,30, 160,90, 40,170, 90,-20 }) }, 30),
      WithZ({ MakePath({ 30,-10, 80,-10, 80,200, 30,200 }), MakePath({ 0,160, 170,10, 160,170 }) }, 50) };
  }

  void AddInput(ReuseableDataContainer64& data, const ReuseInput& input)
  {
    data.AddPaths(input.subject, PathType::Subject, false);
    data.AddPaths(input.subject_open, PathType::Subject, true);
    data.AddPaths(input.clip, PathType::Clip, false);
  }

  void AddInput(Clipper64& clipper, const ReuseInput& input)
  {
    clipper.AddSubject(input.subject);
    clipper.AddOpenSubject(input.subject_open);
    clipper.AddClip(input.clip);
  }

  void SetZ(Clipper64& clipper)
  {
#ifdef USINGZ
    clipper.SetZCallback([](const Point64& e1bot, const Point64& e1top, const Point64& e2bot, const Point64& e2top,
      Point64& pt)
      {
        pt.z = e1bot.z + e1top.z * 100 + e2bot.z * 10000 + e2top.z * 1000000;
      });
#else
    (void)clipper;
#endif
  }

  void ExpectSamePaths(const Paths64& actual, const Paths64& expected, const std::string& where)
  {
    ASSERT_EQ(actual, expected) << where;
#ifdef USINGZ
    for (size_t i = 0; i < actual.size(); ++i)
      for (size_t j = 0; j < actual[i].size(); ++j)
        EXPECT_EQ(actual[i][j].z, expected[i][j].z) << where << ", path " << i << ", point " << j;
#endif
  }

  // the same nesting, with the same polygons in the same order at each level
  void ExpectSameTree(const PolyPath64& actual, const PolyPath64& expected, const std::string& where)
  {
    ASSERT_EQ(actual.Count(), expected.Count()) << where;

    for (size_t i = 0; i < actual.Count(); ++i)
    {
      const std::string child = where + ", child " + std::to_string(i);
      ExpectSamePaths({ actual[i]->Polygon() }, { expected[i]->Polygon() }, child);
      ExpectSameTree(*actual[i], *expected[i], child);
    }
  }

  // every clip type and fill rule gives the same closed and open paths, and the same PolyTree, from both clippers
  void ExpectSameResults(Clipper64& actual, Clipper64& expected)
  {
    const ClipType clip_types[] = { ClipType::Intersection, ClipType::Union, ClipType::Difference, ClipType::Xor };
    const FillRule fill_rules[] = { FillRule::EvenOdd, FillRule::NonZero, FillRule::Positive, FillRule::Negative };

    for (ClipType ct : clip_types)
      for (FillRule fr : fill_rules)
      {
        const std::string where = "clip type " + std::to_string(int(ct)) + ", fill rule " + std::to_string(int(fr));
        Paths64 closed, open, expected_closed, expected_open;
        EXPECT_TRUE(actual.Execute(ct, fr, closed, open)) << where;
        EXPECT_TRUE(expected.Execute(ct, fr, expected_closed, expected_open)) << where;
        ExpectSamePaths(closed, expected_closed, where);
        ExpectSamePaths(open, expected_open, where);

        PolyTree64 tree, expected_tree;
        EXPECT_TRUE(actual.Execute(ct, fr, tree, open)) << where;
        EXPECT_TRUE(expected.Execute(ct, fr, expected_tree, expected_open)) << where;
        ExpectSameTree(tree, expected_tree, where);
        ExpectSamePaths(open, expected_open, where);
      }
  }

}

TEST(Clipper2Tests, TestReuseableDataMatchesAddedPaths)
{
  const ReuseInput input = MakeReuseInput();
  ReuseableDataContainer64 data;
  AddInput(data, input);

  Clipper64 reused, direct;
  SetZ(reused);
  SetZ(direct);
  reused.AddReuseableData(data);
  AddInput(direct, input);
  ExpectSameResults(reused, direct);
}

TEST(Clipper2Tests, TestReuseableDataAttachedTwice) // PolyClipping/Clipper2#25
{
  // the second attach used to share the first one's vertices, which the sweep tells edges apart by
  const ReuseInput input = MakeReuseInput();
  const Paths64 extra = WithZ({ MakePath({ 60,-30, 190,40, 120,180 }) }, 60);
  ReuseableDataContainer64 data;
  AddInput(data, input);

  Clipper64 reused, direct;
  SetZ(reused);
  SetZ(direct);
  reused.AddReuseableData(data);
  reused.AddReuseableData(data);
  AddInput(direct, input);
  AddInput(direct, input);
  ExpectSameResults(reused, direct);

  // paths of its own between the attaches, and a third attach
  Clipper64 mixed, mixed_direct;
  SetZ(mixed);
  SetZ(mixed_direct);
  mixed.AddReuseableData(data);
  mixed.AddSubject(extra);
  mixed.AddReuseableData(data);
  mixed.AddReuseableData(data);
  AddInput(mixed_direct, input);
  mixed_direct.AddSubject(extra);
  AddInput(mixed_direct, input);
  AddInput(mixed_direct, input);
  ExpectSameResults(mixed, mixed_direct);
}

TEST(Clipper2Tests, TestReuseableDataSharedByClippers)
{
  const ReuseInput input = MakeReuseInput();
  ReuseableDataContainer64 data;
  AddInput(data, input);

  Clipper64 first, second, direct, direct_twice;
  SetZ(first);
  SetZ(second);
  SetZ(direct);
  SetZ(direct_twice);
  first.AddReuseableData(data);
  second.AddReuseableData(data);
  second.AddReuseableData(data);
  AddInput(direct, input);
  AddInput(direct_twice, input);
  AddInput(direct_twice, input);
  ExpectSameResults(first, direct);
  ExpectSameResults(second, direct_twice);

  // after Clear a clipper attaches the container afresh
  second.Clear();
  second.AddReuseableData(data);
  ExpectSameResults(second, direct);
}

TEST(Clipper2Tests, TestReuseableDataAttachedWhileEmpty)
{
  // a container attached with no local minima, while empty and then with only a flat path, lends no vertices, so
  // its first attach with local minima shares them like any first attach
  const ReuseInput input = MakeReuseInput();
  const Paths64 flat = WithZ({ MakePath({ 0,5, 10,5, 20,5 }) }, 80);
  ReuseableDataContainer64 data;

  Clipper64 reused, direct;
  SetZ(reused);
  SetZ(direct);
  reused.AddReuseableData(data);
  data.AddPaths(flat, PathType::Subject, false);
  reused.AddReuseableData(data);
  AddInput(data, input);
  reused.AddReuseableData(data);
  direct.AddSubject(flat);
  AddInput(direct, input);
  ExpectSameResults(reused, direct);
}
