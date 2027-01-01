//! The description of a model: the elements of its files, with their places.
//!
//! This is the first stage of loading. Nothing is interpreted yet, and
//! everything keeps its order, so converters and a writer can work on it.

use crate::paths;
use crate::report::Place;

/// The number of a node in its [`Document`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) struct NodeId(usize);

/// The elements of a model file and of the files it includes.
///
/// An `include` element stays where it was and holds the elements of its file,
/// each with its place in that file. [`Element::children`] looks through it.
/// In the same way a custom text keeps the aerial block that it holds, see
/// [`Element::block`].
#[derive(Clone, Debug)]
pub struct Document {
    nodes: Vec<NodeData>,
    root: NodeId,
    /// Comments outside of root elements.
    outer_comments: Vec<OuterComments>,
}

/// The comments before and after the root element of a file or block.
#[derive(Clone, Debug)]
struct OuterComments {
    root: NodeId,
    before: Vec<String>,
    after: Vec<String>,
}

#[derive(Clone, Debug)]
struct NodeData {
    parent: Option<NodeId>,
    place: Place,
    content: Content,
}

#[derive(Clone, Debug)]
enum Content {
    Element(ElementData),
    Text { text: String, is_cdata: bool },
    Comment(String),
}

#[derive(Clone, Debug)]
struct ElementData {
    name: String,
    attributes: Vec<Attribute>,
    children: Vec<NodeId>,
    /// For an `include`: the root element of its file. What is inside that
    /// belongs to the `include` now.
    included: Option<NodeId>,
    /// For a custom text: the root element of the aerial block in it. For a part of a JSBSim
    /// aircraft: the root element of the file that it names.
    block: Option<NodeId>,
}

/// An attribute as it is written.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Attribute {
    /// Its name, with a prefix if it has one.
    pub name: String,
    /// Its value, unchanged except that `&lt;` and the like are replaced.
    pub value: String,
    /// Where its name begins.
    pub place: Place,
}

/// An element of a [`Document`].
#[derive(Clone, Copy, Debug)]
pub struct Element<'a> {
    document: &'a Document,
    id: NodeId,
    place: &'a Place,
    data: &'a ElementData,
}

/// Something inside an element.
#[derive(Clone, Copy, Debug)]
pub enum Node<'a> {
    /// Another element.
    Element(Element<'a>),
    /// Text that is not only white space.
    Text {
        /// The text.
        text: &'a str,
        /// Whether it stands in `<![CDATA[...]]>`. MuJoCo reads no other text.
        is_cdata: bool,
        /// Where the text begins, after `<![CDATA[` if it has that.
        place: &'a Place,
    },
    /// The text of a comment.
    Comment(&'a str),
}

impl Document {
    /// A document with an empty root element.
    pub(crate) fn new(root: &str, place: Place) -> Self {
        let nodes = vec![NodeData { parent: None, place, content: Content::element(root) }];
        Self { nodes, root: NodeId(0), outer_comments: Vec::new() }
    }

    /// Keeps the comments outside of the root element, if there are any.
    pub(crate) fn set_outer_comments(&mut self, before: Vec<String>, after: Vec<String>) {
        if !(before.is_empty() && after.is_empty()) {
            self.outer_comments.push(OuterComments { root: self.root, before, after });
        }
    }

    /// The comments before and after the root element of a file or block.
    pub(crate) fn outer_comments(&self, root: NodeId) -> (&[String], &[String]) {
        let found = self.outer_comments.iter().find(|comments| comments.root == root);
        found.map_or((&[], &[]), |comments| (&comments.before, &comments.after))
    }

    /// All elements, also those of includes and blocks, in no certain order.
    pub(crate) fn elements(&self) -> impl Iterator<Item = Element<'_>> {
        (0..self.nodes.len()).filter_map(|id| self.element(NodeId(id)))
    }

    /// The outermost element.
    #[must_use]
    pub fn root(&self) -> Element<'_> {
        let node = &self.nodes[self.root.0];
        let Content::Element(data) = &node.content else {
            unreachable!("the root is made as an element and never replaced")
        };
        Element { document: self, id: self.root, place: &node.place, data }
    }

    /// How many elements, texts and comments there are.
    #[must_use]
    pub fn size(&self) -> usize {
        self.nodes.len()
    }

    pub(crate) fn root_id(&self) -> NodeId {
        self.root
    }

    /// The element with this number, if it is one.
    pub(crate) fn element(&self, id: NodeId) -> Option<Element<'_>> {
        match self.node(id) {
            Some(Node::Element(element)) => Some(element),
            _ => None,
        }
    }

    pub(crate) fn node(&self, id: NodeId) -> Option<Node<'_>> {
        let node = self.nodes.get(id.0)?;
        Some(match &node.content {
            Content::Element(data) => {
                Node::Element(Element { document: self, id, place: &node.place, data })
            }
            Content::Text { text, is_cdata } => {
                Node::Text { text, is_cdata: *is_cdata, place: &node.place }
            }
            Content::Comment(text) => Node::Comment(text),
        })
    }

    /// Everything directly inside an element, without looking through includes.
    pub(crate) fn child_ids(&self, id: NodeId) -> &[NodeId] {
        match self.nodes.get(id.0).map(|node| &node.content) {
            Some(Content::Element(data)) => &data.children,
            _ => &[],
        }
    }

    /// Adds an element at the end of `parent`, which must be an element.
    pub(crate) fn add_element(&mut self, parent: NodeId, name: &str, place: Place) -> NodeId {
        self.add(parent, place, Content::element(name))
    }

    /// Adds text at the end of an element.
    pub(crate) fn add_text(&mut self, parent: NodeId, text: String, is_cdata: bool, place: Place) {
        self.add(parent, place, Content::Text { text, is_cdata });
    }

    /// Adds a comment at the end of an element.
    pub(crate) fn add_comment(&mut self, parent: NodeId, text: String, place: Place) {
        self.add(parent, place, Content::Comment(text));
    }

    /// Makes an element that belongs to no other yet, see [`replace`](Self::replace).
    pub(crate) fn new_element(&mut self, name: &str, place: Place) -> NodeId {
        self.nodes.push(NodeData { parent: None, place, content: Content::element(name) });
        NodeId(self.nodes.len() - 1)
    }

    /// The same for a comment.
    pub(crate) fn new_comment(&mut self, text: String, place: Place) -> NodeId {
        self.nodes.push(NodeData { parent: None, place, content: Content::Comment(text) });
        NodeId(self.nodes.len() - 1)
    }

    pub(crate) fn parent_id(&self, id: NodeId) -> Option<NodeId> {
        self.nodes.get(id.0)?.parent
    }

    fn add(&mut self, parent: NodeId, place: Place, content: Content) -> NodeId {
        let id = NodeId(self.nodes.len());
        self.nodes.push(NodeData { parent: Some(parent), place, content });
        if let Some(data) = self.data_mut(parent) {
            data.children.push(id);
        }
        id
    }

    fn data_mut(&mut self, id: NodeId) -> Option<&mut ElementData> {
        match self.nodes.get_mut(id.0).map(|node| &mut node.content) {
            Some(Content::Element(data)) => Some(data),
            _ => None,
        }
    }

    /// Sets an attribute. A new one goes behind the others, an existing one keeps
    /// its position.
    pub(crate) fn set_attribute(&mut self, id: NodeId, name: &str, value: String, place: Place) {
        let Some(data) = self.data_mut(id) else { return };
        match data.attributes.iter_mut().find(|attribute| attribute.name == name) {
            Some(attribute) => {
                attribute.value = value;
                attribute.place = place;
            }
            None => data.attributes.push(Attribute { name: name.to_owned(), value, place }),
        }
    }

    /// Adds an attribute whose name the element does not have yet. Looking for it
    /// each time would be slow for elements with thousands of attributes.
    pub(crate) fn push_attribute(&mut self, id: NodeId, name: &str, value: String, place: Place) {
        if let Some(data) = self.data_mut(id) {
            data.attributes.push(Attribute { name: name.to_owned(), value, place });
        }
    }

    /// Adds everything of another document, which belongs to no element yet.
    /// Returns its root.
    fn graft(&mut self, other: Self) -> NodeId {
        let offset = self.nodes.len();
        let shift = |id: NodeId| NodeId(id.0 + offset);
        for mut node in other.nodes {
            node.parent = node.parent.map(shift);
            if let Content::Element(data) = &mut node.content {
                data.children.iter_mut().for_each(|child| *child = shift(*child));
                data.included = data.included.map(shift);
                data.block = data.block.map(shift);
            }
            self.nodes.push(node);
        }
        let comments = other.outer_comments.into_iter();
        self.outer_comments.extend(
            comments.map(|comments| OuterComments { root: shift(comments.root), ..comments }),
        );
        shift(other.root)
    }

    /// Puts what the root element of `file` holds into an `include` element.
    pub(crate) fn fill_include(&mut self, include: NodeId, file: Self) {
        let root = self.graft(file);
        let children = self.data_mut(root).map(|data| std::mem::take(&mut data.children));
        let children = children.unwrap_or_default();
        for &child in &children {
            self.nodes[child.0].parent = Some(include);
        }
        if let Some(data) = self.data_mut(include) {
            data.children = children;
            data.included = Some(root);
        }
    }

    /// Makes `block` the aerial block of a custom text.
    pub(crate) fn set_block(&mut self, text: NodeId, block: Self) {
        let root = self.graft(block);
        self.move_block(text, root);
    }

    /// The same with an element that is in this document already.
    pub(crate) fn move_block(&mut self, text: NodeId, block: NodeId) {
        self.nodes[block.0].parent = Some(text);
        if let Some(data) = self.data_mut(text) {
            data.block = Some(block);
        }
    }

    /// Replaces a node inside an element by others, which can be none.
    pub(crate) fn replace(&mut self, old: NodeId, new: &[NodeId]) {
        let Some(parent) = self.nodes[old.0].parent else { return };
        for id in new {
            self.nodes[id.0].parent = Some(parent);
        }
        if let Some(data) = self.data_mut(parent)
            && let Some(position) = data.children.iter().position(|&child| child == old)
        {
            data.children.splice(position..=position, new.iter().copied());
        }
    }
}

impl Content {
    fn element(name: &str) -> Self {
        Self::Element(ElementData {
            name: name.to_owned(),
            attributes: Vec::new(),
            children: Vec::new(),
            included: None,
            block: None,
        })
    }
}

impl<'a> Element<'a> {
    /// Its name, with a prefix if it has one.
    #[must_use]
    pub fn name(&self) -> &'a str {
        &self.data.name
    }

    /// Where it begins.
    #[must_use]
    pub fn place(&self) -> &'a Place {
        self.place
    }

    /// Its attributes in the order in which they are written.
    #[must_use]
    pub fn attributes(&self) -> &'a [Attribute] {
        &self.data.attributes
    }

    /// The attribute with this name.
    #[must_use]
    pub fn attribute(&self, name: &str) -> Option<&'a Attribute> {
        self.data.attributes.iter().find(|attribute| attribute.name == name)
    }

    /// The value of the attribute with this name.
    #[must_use]
    pub fn value(&self, name: &str) -> Option<&'a str> {
        self.attribute(name).map(|attribute| attribute.value.as_str())
    }

    /// Everything directly inside it, as written: also text, comments and
    /// `include` elements.
    pub fn nodes(&self) -> impl Iterator<Item = Node<'a>> + use<'a> {
        let document = self.document;
        self.data.children.iter().filter_map(move |&id| document.node(id))
    }

    /// The elements directly inside it. The elements of an included file take the
    /// place of the `include`.
    #[must_use]
    pub fn children(&self) -> Children<'a> {
        Children { document: self.document, waiting: vec![self.data.children.iter()] }
    }

    /// The elements directly inside it that have this name.
    pub fn children_named<'n>(&self, name: &'n str) -> impl Iterator<Item = Self> + use<'a, 'n> {
        self.children().filter(move |child| child.name() == name)
    }

    /// The aerial block that this custom text holds: as CDATA, as an attribute, or
    /// in the file that it names. Everything in it has its place in the real file. A part
    /// of a JSBSim aircraft has the root element of the file that it names here.
    /// It is not among the [`children`](Self::children).
    #[must_use]
    pub fn block(&self) -> Option<Self> {
        self.document.element(self.data.block?)
    }

    /// For an `include`: the root element of its file, without what was in it.
    pub(crate) fn included_root(&self) -> Option<Self> {
        self.document.element(self.data.included?)
    }

    /// The element around it, which can be an `include`.
    #[must_use]
    pub fn parent(&self) -> Option<Self> {
        let parent = self.document.nodes.get(self.id.0)?.parent?;
        self.document.element(parent)
    }

    /// The element around it as MuJoCo sees it, where includes do not exist.
    pub(crate) fn holder(&self) -> Option<Self> {
        let mut around = self.parent();
        while let Some(include) = around.filter(|element| element.name() == "include") {
            around = include.parent();
        }
        around
    }

    pub(crate) fn document(&self) -> &'a Document {
        self.document
    }

    pub(crate) fn id(&self) -> NodeId {
        self.id
    }

    /// The folder of the included file that it comes from. `None` for the
    /// elements of the main file.
    pub(crate) fn included_from(&self) -> Option<&'a str> {
        let mut around = self.parent();
        while let Some(element) = around {
            if let Some(root) = element.included_root() {
                return Some(paths::folder(&root.place.file));
            }
            around = element.parent();
        }
        None
    }
}

/// See [`Element::children`].
#[derive(Clone, Debug)]
pub struct Children<'a> {
    document: &'a Document,
    /// The rest of the element, and of each include that is being looked through.
    waiting: Vec<std::slice::Iter<'a, NodeId>>,
}

impl<'a> Iterator for Children<'a> {
    type Item = Element<'a>;

    fn next(&mut self) -> Option<Element<'a>> {
        while let Some(rest) = self.waiting.last_mut() {
            let Some(&id) = rest.next() else {
                self.waiting.pop();
                continue;
            };
            let Some(element) = self.document.element(id) else { continue };
            if element.name() != "include" {
                return Some(element);
            }
            self.waiting.push(element.data.children.iter());
        }
        None
    }
}
